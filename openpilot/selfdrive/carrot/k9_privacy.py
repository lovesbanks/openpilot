"""K9 전용 설정: 개발자·커뮤니티 서버로 보내는 자동 전송을 막는다.

막는 것: 주행 시작 진단 로그(tmux) 업로드(DSM, carrot_logs, G4 서버, 디스코드), 설정 통계(cpv),
기기 IP 보고(cweb_push, heartbeat), 업데이트 알림(cwp notify).
2026-12-17 추가(BLOCK_MANUAL_REPORTS): 당근웹 "로그 보내기" 버튼, 복구 모드 로그 보내기, 지원 요청(디스코드),
영상·진단 업로드처럼 직접 눌러 보내는 것도 당근·G4 개발자 쪽으로는 보내지 않는다.
막지 않는 것: comma 자체 서비스, 지도·모델 다운로드.
다시 켜려면 BLOCK_EXTERNAL_REPORTS = False 로 바꾼다.
"""
BLOCK_EXTERNAL_REPORTS = True
BLOCK_MANUAL_REPORTS = True
K9_DISABLED = {"configured": False, "ok": False, "skipped": True, "disabled": True, "error": "K9: external report disabled"}
