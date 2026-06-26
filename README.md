# PL330 mem2mem DMA IP — v1 / v2

같은 PL330 메모리-투-메모리 DMA IP를 **두 가지 자율 생성 파이프라인**으로 만든 산출물입니다.
각 버전은 독립 폴더(`v1/`, `v2/`)로 분리되어 있고, 핵심 SSOT(스펙 yaml + RTL + TB + 문서)만 담았습니다.

| | **v1** | **v2** |
|---|---|---|
| 출처 | `pl330_mem2mem_channel` (oag_claude 엔진) | `pl330-verify` (oag_codex 엔진) |
| RTL | 2,744줄 / 3모듈 (`top`, `channel`, `axi_master`) | 6,140줄 / 14모듈 (세분화 아키텍처) |
| 마감 상태 | **development_closed** (readiness=pass) | **draft** (미마감) |
| 시뮬레이션 | **30/30 PASS** (기록됨) | 1 testcase 기록 (live_hdl_product_slice) |
| 커버리지 | 17.3% (181/1046 bins, smoke) | — |
| Mutation | 8개 중 3 killed / 5 survived | — |
| signoff_ready | false (개발등급) | false |

## 어느 게 더 완성도 높은가
**v1이 더 완성도 높습니다.** 좁은 범위지만 동작·검증·마감(closure 영수증)이 모두 갖춰진
development-grade 산출물입니다. v2는 모듈 분해와 RTL 분량은 더 크고 아키텍처는 더 야심차지만,
핵심 경로 미구현 등으로 아직 미마감입니다.

### v2의 알려진 갭 (open failure tickets 요약)
- **autonomous DMALD/DMAST 채널 PC advance 미구현** — instruction-fetch 모드에서 DMAST write가 안 나감 (핵심 DMA 경로)
- **MFIFO unaligned transfer WSTRB byte-lane 마스킹 누락** — partial-beat인데 WSTRB가 full-width (데이터 무결성 리스크)
- contract evidence gap, endian latch / watchdog arming 관련 티켓 등 (총 8건, 모두 open)

> ⚠️ 두 버전 모두 **development-grade**입니다. 사인오프(양산) 등급은 사람 검토 + 추가 형식검증/뮤테이션이 필요합니다.

## 폴더 구조 (버전 공통)
```
vN/
├── rtl/          # RTL 소스 (설계 SSOT)
├── ontology/     # 스펙 SSOT yaml (requirements, contracts, verification_plan, design_rules, domain_intent, modeling, ...)
├── req/          # 요구사항 원본 (requirements / source_claims / locked_truth)
├── doc/          # 설계·인터페이스·검증 문서 (.md)
├── scripts/      # run_lint.sh (린트)
└── README.md     # IP별 상세 설명
```

## 실행
```bash
cd v1   # 또는 v2
./scripts/run_lint.sh     # 린트
```

> 본 배포본은 **RTL + 스펙(SSOT) + 문서** 중심입니다.
> 테스트벤치(`tb/`)·릴리스(`signoff/`)·검증 증거 덤프·OAG 프로세스 부기(decision receipt, run_state,
> obligations, handoff 등)·빌드 산출물(sim_build, waves, *.vcd)·TRM 원문 PDF는 제외했습니다.
> 위 표의 검증 수치(테스트/커버리지/뮤테이션)는 **생성 당시 기록 기준**이며 본 배포본에 산출물은 포함되지 않습니다.
