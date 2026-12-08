#!/usr/bin/env python3
"""
Qwen3-VL-8B M6 인식기 QLoRA 학습 (원격 RTX 5070 12 GB, Windows venv). 데이터: build_lora_data.py 출력.

- 언어 모델 4-bit(nf4) + LoRA (q,k,v,o,gate,up,down), 영상 인코더·mmproj는 고정 -> 학습 후 llama.cpp용 mmproj를 그대로 씀
- 손실은 assistant 응답 토큰만
- 검증: 에폭마다 val 손실, 마지막에 val 응답 생성 후 hazard 정확도 (빠른 확인용. 본 평가는 GGUF 변환 후 eval_dataset_v2 test)

    python train_lora.py --data C:\\infra_vlm\\lora\\m6_p3 --base C:\\infra_vlm\\hf\\Qwen3-VL-8B-Instruct --out C:\\infra_vlm\\lora\\run1
    python train_lora.py ... --merge-only     # 학습된 어댑터를 bf16 기본 모델에 합쳐 <out>/merged 저장 (GGUF 변환용)
"""

import argparse
import json
import math
import os
import random
import time

import torch
from PIL import Image
from transformers import AutoProcessor, BitsAndBytesConfig, Qwen3VLForConditionalGeneration


def load(path):
    return [json.loads(l) for l in open(path, encoding="utf-8")]


def to_hf(msgs, root):
    out = []
    for m in msgs:
        if isinstance(m["content"], str):
            out.append({"role": m["role"], "content": [{"type": "text", "text": m["content"]}]})
        else:
            out.append({"role": m["role"], "content": [
                {"type": "image", "image": Image.open(os.path.join(root, c["image"])).convert("RGB")}
                if c["type"] == "image" else c for c in m["content"]]})
    return out


def encode(proc, rec, root, device):
    msgs = to_hf(rec["messages"], root)
    full = proc.apply_chat_template(msgs, tokenize=True, return_dict=True, return_tensors="pt")
    prompt = proc.apply_chat_template(msgs[:-1], tokenize=True, return_dict=True, return_tensors="pt",
                                      add_generation_prompt=True)
    n = prompt["input_ids"].shape[1]
    labels = full["input_ids"].clone()
    labels[:, :n] = -100
    return {k: v.to(device) for k, v in full.items()}, labels.to(device)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--base", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=2)
    ap.add_argument("--lr", type=float, default=1e-4)
    ap.add_argument("--rank", type=int, default=16)
    ap.add_argument("--accum", type=int, default=8)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--merge-only", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    random.seed(a.seed)
    torch.manual_seed(a.seed)
    proc = AutoProcessor.from_pretrained(a.base)

    if a.merge_only:
        from peft import PeftModel
        model = Qwen3VLForConditionalGeneration.from_pretrained(a.base, dtype=torch.bfloat16, device_map="cpu")
        model = PeftModel.from_pretrained(model, os.path.join(a.out, "adapter")).merge_and_unload()
        model.save_pretrained(os.path.join(a.out, "merged"), safe_serialization=True)
        proc.save_pretrained(os.path.join(a.out, "merged"))
        print("merged ->", os.path.join(a.out, "merged"))
        return

    from peft import LoraConfig, get_peft_model
    bnb = BitsAndBytesConfig(load_in_4bit=True, bnb_4bit_quant_type="nf4", bnb_4bit_compute_dtype=torch.bfloat16,
                             bnb_4bit_use_double_quant=True, llm_int8_skip_modules=["visual", "lm_head"])
    model = Qwen3VLForConditionalGeneration.from_pretrained(a.base, quantization_config=bnb, dtype=torch.bfloat16,
                                                            device_map={"": 0})
    # prepare_model_for_kbit_training은 양자화 안 한 층(visual, embed, lm_head)을 fp32로 올려 12 GB를 넘김 -> bf16 유지
    model.gradient_checkpointing_enable(gradient_checkpointing_kwargs={"use_reentrant": False})
    model.enable_input_require_grads()
    # 언어 모델 층만 (영상 인코더 visual.* 제외)
    targets = r".*language_model.*\.(q_proj|k_proj|v_proj|o_proj|gate_proj|up_proj|down_proj)"
    model = get_peft_model(model, LoraConfig(r=a.rank, lora_alpha=2 * a.rank, lora_dropout=0.05,
                                             target_modules=targets, task_type="CAUSAL_LM"))
    model.print_trainable_parameters()

    train, val = load(os.path.join(a.data, "train.jsonl")), load(os.path.join(a.data, "val.jsonl"))
    opt = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=a.lr, weight_decay=0.0)
    total = a.epochs * math.ceil(len(train) / a.accum)
    sched = torch.optim.lr_scheduler.LambdaLR(
        opt, lambda s: min(1.0, (s + 1) / max(1, total // 20)) * 0.5 * (1 + math.cos(math.pi * s / total)))
    log = open(os.path.join(a.out, "train_log.jsonl"), "a", encoding="utf-8")
    step, t0 = 0, time.time()
    for ep in range(a.epochs):
        model.train()
        order = random.sample(range(len(train)), len(train))
        run = 0.0
        for i, idx in enumerate(order):
            inputs, labels = encode(proc, train[idx], a.data, model.device)
            loss = model(**inputs, labels=labels).loss / a.accum
            loss.backward()
            run += loss.item()
            if (i + 1) % a.accum == 0 or i == len(order) - 1:
                torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
                opt.step()
                sched.step()
                opt.zero_grad(set_to_none=True)
                step += 1
                rec = {"epoch": ep, "step": step, "loss": round(run, 4), "lr": sched.get_last_lr()[0],
                       "elapsed_s": round(time.time() - t0), "mem_gb": round(torch.cuda.max_memory_allocated() / 1e9, 2)}
                log.write(json.dumps(rec) + "\n")
                log.flush()
                if step % 10 == 0:
                    print(rec, flush=True)
                run = 0.0
        model.eval()
        with torch.no_grad():
            vl = []
            for r in val:
                inputs, labels = encode(proc, r, a.data, model.device)
                vl.append(model(**inputs, labels=labels).loss.item())
        rec = {"epoch": ep, "val_loss": round(sum(vl) / len(vl), 4), "elapsed_s": round(time.time() - t0)}
        log.write(json.dumps(rec) + "\n")
        log.flush()
        print(rec, flush=True)
        model.save_pretrained(os.path.join(a.out, "adapter"))

    # 빠른 확인: val 응답 생성 -> hazard 일치율
    hits, n = 0, 0
    with torch.no_grad():
        for r in val:
            msgs = to_hf(r["messages"][:-1], a.data)
            inp = proc.apply_chat_template(msgs, tokenize=True, return_dict=True, return_tensors="pt",
                                           add_generation_prompt=True).to(model.device)
            out = model.generate(**inp, max_new_tokens=300, do_sample=False)
            text = proc.batch_decode(out[:, inp["input_ids"].shape[1]:], skip_special_tokens=True)[0]
            try:
                hz = json.loads(text)["hazard"]
            except Exception:  # noqa: BLE001
                hz = "INVALID"
            hits += hz == json.loads(r["messages"][2]["content"])["hazard"]
            n += 1
    rec = {"val_hazard_acc": round(hits / n, 4), "n": n}
    log.write(json.dumps(rec) + "\n")
    print(rec, flush=True)


if __name__ == "__main__":
    main()
