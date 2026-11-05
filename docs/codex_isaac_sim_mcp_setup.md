# Codex CLI와 Isaac Sim MCP 연결

2026-10-14 로컬 환경에서 확인한 설정과 검증 결과.

## 기존 설정 및 Git 상태

- `.vscode/mcp.json`: `servers.isaac-sim.command`에 아래 실행 스크립트가 설정되어 있다.
- `~/.claude.json`: 이 프로젝트의 `mcpServers.isaac-sim`도 같은 스크립트를 사용한다. 형식은 `stdio`이며 추가 인자와 환경변수는 없다.
- 실행 스크립트: `/home/tupa/isaacsim-mcp-server/scripts/run_mcp_server.sh`.
- 확인 당시 브랜치: `chore/source-import-20261014`, HEAD: `47181ae`. 작업 트리는 깨끗했다.
- 로컬 `origin/main`은 `8eafe32`로 남아 있다. 원격 조회는 GitHub 인증이 없어 실패했으므로 사용자 전달 병합 커밋 `c25b5b5`는 이번 작업에서 재확인하지 못했다. 브랜치 전환이나 소스 동기화는 수행하지 않았다.

## 적용한 Codex 설정

다음 명령으로 기존 사용자 설정을 유지하면서 전역 MCP 서버를 추가했다.

```bash
codex mcp add isaac-sim -- /home/tupa/isaacsim-mcp-server/scripts/run_mcp_server.sh
codex mcp get isaac-sim
```

`~/.codex/config.toml`의 추가 항목:

```toml
[mcp_servers.isaac-sim]
command = "/home/tupa/isaacsim-mcp-server/scripts/run_mcp_server.sh"
```

별도 API 키는 이 로컬 연결에 필요하지 않았다. 기존 Claude와 VS Code 설정은 수정하지 않았다. Codex를 새로 실행해 설정을 불러온 후 `/mcp`에서 확인한다.

## Isaac Sim 실행

기존 MCP 저장소의 기본 런처는 존재하지 않는 `~/isaacsim/isaac-sim.sh`를 가리킨다. 실제 설치된 환경은 `/home/tupa/miniconda3/envs/env_isaaclab`이며, 다음 명령으로 Isaac Sim 5.0.0과 MCP 확장을 실행해 검증했다.

```bash
/home/tupa/miniconda3/envs/env_isaaclab/bin/isaacsim \
  --ext-folder /home/tupa/isaacsim-mcp-server \
  --enable isaac.sim.mcp_extension \
  --/exts/isaac.sim.mcp/server.port=8766 \
  --/exts/isaac.sim.mcp/server.host=localhost \
  --/app/window/enabled=false \
  --/app/autoLoadLastStage=false \
  --/log/file=/tmp/isaac_codex_mcp.log
```

GUI를 사용할 때는 `--/app/window/enabled=false`를 생략한다. 기존 Isaac Sim이 실행 중이면 중복 실행하지 말고 해당 인스턴스에서 확장을 활성화한다. stdio MCP 서버는 기본적으로 `localhost:8766`의 Isaac Sim 확장과 통신한다. 다른 포트를 사용할 경우 확장의 `server.port`와 MCP 서버의 `ISAAC_MCP_PORT`를 일치시켜야 한다.

## 실제 호출 검증

1. Python MCP SDK로 stdio `initialize`, `tools/list`, `tools/call(get_scene_info)`를 실행했다.
2. Codex CLI 0.162.1의 `app-server --stdio`를 통해 임시 스레드를 생성하고 `mcpServerStatus/list`와 `mcpServer/tool/call`을 실행했다. 모델 응답 생성은 실행하지 않았다.
3. 두 경로 모두 `IsaacSimMCP` 서버의 42개 도구를 확인했고 장면 조회가 성공했다. Codex 호출의 `isError`는 `false`이며, 반환 내용의 `status`도 `success`였다.

```json
{
  "status": "success",
  "message": "pong",
  "stage_path": "",
  "prim_count": 14
}
```

조회 대상은 저장 경로가 없는 빈 Stage였다. Prim 변경, Stage 저장, Play/Step은 수행하지 않았다. 프로젝트 Stage, 로봇, ROS/FAST-LIO/Nav2 통합 실행은 아직 검증하지 않았다. MCP 저장소는 5.1.0을 대상으로 안내하지만, 이번에 확인한 5.0.0 호환 범위는 서버 연결과 장면 정보 조회까지다.

최초 샌드박스 실행은 로컬 소켓 접근이 차단되어 실패했다. 승인된 샌드박스 밖 실행으로 재검증했다. 재현용 임시 클라이언트는 `/tmp/verify_isaac_mcp.py`, `/tmp/verify_codex_isaac_mcp.py`에 있고 `/tmp` 파일은 영구 보관되지 않을 수 있다.

Codex에서 다음과 같이 첫 조회를 요청할 수 있다.

```text
isaac-sim MCP의 get_scene_info를 호출해서 연결과 현재 Stage를 확인해줘.
현재 Prim과 Action Graph 구성만 조회하고 변경하거나 시뮬레이션을 시작하지 마.
```

공식 설정 참고: [OpenAI MCP 문서](https://learn.chatgpt.com/docs/extend/mcp?surface=cli).
