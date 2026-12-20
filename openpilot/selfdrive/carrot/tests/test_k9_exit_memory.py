from openpilot.selfdrive.carrot.k9_exit_memory import ExitMemory, MAX_ENTRIES

def test_k9_exit_memory():
  m=ExitMemory("")
  assert not m.hit(35.3,126.5,200,'R',250)
  m.note_open(35.3,126.5,200,'R',250); m.note_started('R'); assert m.note_done()
  assert m.hit(35.3005,126.5,205,'R',260)          # 약 55m 떨어짐, 남은거리 260 <= 250+20
  assert not m.hit(35.3005,126.5,20,'R',260)       # 반대 방향
  assert not m.hit(35.3005,126.5,205,'L',260)      # 반대쪽 분기
  assert not m.hit(35.31,126.5,205,'R',260)        # 1.1km 떨어짐
  assert not m.hit(35.3005,126.5,205,'R',400)      # 아직 멀다
  assert not m.hit(0,0,205,'R',260)                # GPS 없음
  # 같은 통과에서 두 번 배우지 않음
  m.note_open(35.3,126.5,200,'R',240); m.note_started('R'); assert not m.note_done()
  m.reset_pass(); m.note_open(35.3001,126.5,200,'R',230); m.note_started('R'); assert m.note_done()
  assert len(m.entries)==1 and m.entries[0]['n']==2
  # 시작 안 했으면 저장 안 함
  m.reset_pass(); m.note_open(36,127,0,'R',200); assert not m.note_done()
  # 저장/읽기, 깨진 데이터
  m2=ExitMemory(m.dumps()); assert len(m2.entries)==1
  assert ExitMemory("garbage").entries==[] and ExitMemory('[{"lat":1}]').entries==[]
  # 최대 개수
  m3=ExitMemory("")
  for i in range(MAX_ENTRIES+5):
      m3.reset_pass(); m3.note_open(30+i*0.1,127,0,'R',200); m3.note_started('R'); m3.note_done()
  assert len(m3.entries)==MAX_ENTRIES and len(m3.dumps())<4000
