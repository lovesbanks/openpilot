#!/usr/bin/env python3
"""K9 바깥 깜빡이를 '정비소 진단기 방식'으로 켜 보는 시험(2026-12-24 진욱님). 주차한 채 한 번 쓰는 도구이고 주행 코드와 연결되어 있지 않다.

차 등을 켜는 부품(ICU, 진단 주소 0x770)에 진단 명령을 보낸다. 명령 번호(2F BC15 왼쪽, BC16 오른쪽)는 OVMS(MIT)의
기아 니로·현대 코나 코드에서 왔고 K9에서 통하는지는 모른다. 그래서
  1) 읽기만 하는 질문(3E 00, 22 BC03)에 니로와 같은 모양으로 답할 때만 켜는 명령을 보냄
  2) 시동 켬(통신 살아 있음)·P단·바퀴 정지를 매번 확인하고, 하나라도 아니면 바로 돌려줌
  3) 켜는 명령은 왼쪽·오른쪽 두 가지뿐. 3초 뒤 '차에게 돌려줌'(00)을 보냄
판다는 순정 진단 모드(ELM327)를 쓰므로 안전 코드를 고치지 않는다. openpilot을 멈추고 돌린 뒤 스스로 재부팅한다.

쓰는 법(당근웹 터미널): python /data/openpilot/tools/k9/blinker_diag.py     결과: cat /data/k9_blinker_diag.txt
"""
import os
import signal
import subprocess
import sys
import time

ROOT = '/data/openpilot'
OUT = '/data/k9_blinker_diag.txt'
ICU = 0x770
LEFT, RIGHT = 0x15, 0x16
ELM327, SILENT = 3, 0
HOLD_S = 3.0
FRESH_S = 0.5


class Diag:
  def __init__(self, panda, log, clock=time.monotonic, sleep=time.sleep):
    self.p, self.log, self.clock, self.sleep = panda, log, clock, sleep
    self.gear_t = self.wheel_t = -99.0
    self.park = self.still = False
    self.beat = -99.0
    self.rx = []               # (번호, 자료, 통신선)

  def pump(self):
    """받은 신호를 읽고 P단·바퀴 정지를 갱신. 판다가 꺼지지 않게 심박도 보냄."""
    now = self.clock()
    if now - self.beat > 0.4:
      self.p.send_heartbeat(engaged=False)
      self.beat = now
    for addr, dat, bus in self.p.can_recv():
      if bus == 0 and addr == 0x367 and len(dat) == 8:       # LVR12: P = 0
        self.park, self.gear_t = (dat[4] & 0xF) == 0, now
      elif bus == 0 and addr == 0x386 and len(dat) == 8:     # WHL_SPD11: 바퀴 넷
        self.still, self.wheel_t = all(((dat[i] | dat[i + 1] << 8) & 0x3FFF) == 0 for i in (0, 2, 4, 6)), now
      elif 0x700 <= addr <= 0x7FF and bus < 3:
        self.rx.append((addr, bytes(dat), bus))

  def parked(self):
    now = self.clock()
    return self.park and self.still and now - self.gear_t < FRESH_S and now - self.wheel_t < FRESH_S

  def wait(self, sec):
    end = self.clock() + sec
    while self.clock() < end:
      self.pump()
      self.sleep(0.01)

  def ask(self, addr, data, bus, sec=0.25):
    """짧은 질문 하나를 보내고 첫 답을 돌려줌(없으면 None). 긴 답이면 첫 조각만 쓰고 나머지는 받아 버림."""
    self.pump()
    self.rx.clear()
    self.p.can_send(addr, bytes([len(data)]) + bytes(data) + bytes(7 - len(data)), bus)
    end = self.clock() + sec
    while self.clock() < end:
      self.pump()
      for a, d, b in self.rx:
        if a != addr + 8 or b != bus or len(d) < 4:
          continue
        if d[0] >> 4 == 1:                                    # 긴 답: 이어서 보내라고 해 줌
          self.p.can_send(addr, bytes([0x30, 0, 0, 0, 0, 0, 0, 0]), bus)
          self.wait(0.15)
          return d[2:]
        if d[0] >> 4 == 0 and not (d[1] == 0x7F and d[3] == 0x78):   # 78 = 조금 기다려 달라
          return d[1:1 + (d[0] & 0xF)]
      self.sleep(0.005)
    return None

  def scan(self, bus):
    """'거기 있습니까'(3E 00)만 물어 답하는 부품을 적음. 아무것도 바꾸지 않음."""
    found = []
    for addr in range(0x700, 0x7F8):
      if not addr & 8 and self.ask(addr, [0x3E, 0x00], bus, 0.03) is not None:
        found.append(addr)
    return found

  def lamp(self, did, bus):
    """한쪽을 3초 켰다가 돌려줌. True = 부품이 '알겠다'고 답함."""
    if not self.parked():
      self.log('  P단·정지 확인 안 됨 → 보내지 않음')
      return False
    ok = False
    try:
      r = self.ask(ICU, [0x2F, 0xBC, did, 0x03], bus, 1.0)
      ok = bool(r and r[0] == 0x6F)
      self.log(f"  켜기 답: {r.hex(' ') if r else '없음'}")
      end, last = self.clock() + HOLD_S, self.clock()
      while ok and self.clock() < end:
        self.pump()
        if not self.parked():
          self.log('  P단·정지가 풀림 → 바로 돌려줌')
          break
        if self.clock() - last >= 1.0:
          self.ask(ICU, [0x3E, 0x00], bus, 0.1)
          last = self.clock()
        self.sleep(0.01)
    finally:
      r = self.ask(ICU, [0x2F, 0xBC, did, 0x00], bus)
      self.log(f"  돌려주기 답: {r.hex(' ') if r else '없음'}")
    return ok

  def run(self):
    for bus, param, name in ((0, 1, 'C-CAN(콤마가 물린 선)'), (1, 0, '진단 단자 쪽 선')):
      self.p.set_safety_mode(ELM327, param)
      self.wait(1.0)
      self.log(f"[{name}] P단·정지: {'확인' if self.parked() else '안 됨'}")
      self.log('  답하는 부품: ' + (' '.join(hex(a) for a in self.scan(bus)) or '없음'))
      r = self.ask(ICU, [0x22, 0xBC, 0x03], bus, 1.0) or self.ask(ICU, [0x22, 0xBC, 0x03], bus, 1.0)
      self.log(f"  ICU 읽기 답: {r.hex(' ') if r else '없음'}")
      if not (r and r[:3] == b'\x62\xbc\x03'):
        continue
      r = self.ask(ICU, [0x10, 0x03], bus, 1.0)
      self.log(f"  진단 시작 답: {r.hex(' ') if r else '없음'}")
      if not (r and r[0] == 0x50):
        continue
      try:
        done = []
        for n in range(3):
          for did, side in ((LEFT, '왼쪽'), (RIGHT, '오른쪽')):
            self.log(f"  {n + 1}번째 {side}")
            done.append(self.lamp(did, bus))
            t = 0.0
            while t < 2.0:                                    # 진단 상태를 이어 감
              self.ask(ICU, [0x3E, 0x00], bus, 0.1)
              self.wait(0.9)
              t += 1.0
            if not self.parked():
              return '중단: P단·정지가 아님'
          if not any(done):
            return '부품이 켜기 명령을 받아들이지 않음'
        return '부품이 켜기 명령을 받아들임. 바깥 등은 눈으로 본 것이 답'
      finally:
        self.ask(ICU, [0x10, 0x01], bus)
    return 'ICU가 진단 질문에 답하지 않음'


def stop_openpilot():
  subprocess.call(['tmux', 'kill-session', '-t', 'comma'])
  for sig in ('-INT', '-TERM', '-KILL'):
    for _ in range(20):
      if subprocess.call(['pgrep', '-f', 'manager.py|pandad'], stdout=subprocess.DEVNULL) != 0:
        time.sleep(1.0)
        return True
      time.sleep(0.5)
    subprocess.call(['pkill', sig, '-f', 'manager.py|pandad'])
  return subprocess.call(['pgrep', '-f', 'manager.py|pandad'], stdout=subprocess.DEVNULL) != 0


def main():
  print('10초 뒤 콤마 화면이 꺼지고 시험이 시작됩니다. 1분쯤 바깥 등을 보세요. 끝나면 스스로 재부팅합니다.', flush=True)
  print('그만두려면 지금 Ctrl+C', flush=True)
  time.sleep(10)
  if os.fork():
    return
  os.setsid()
  for s in (signal.SIGHUP, signal.SIGINT):
    signal.signal(s, signal.SIG_IGN)
  signal.signal(signal.SIGTERM, lambda *a: sys.exit(1))
  f = open(OUT, 'w', encoding='utf-8')
  null = os.open(os.devnull, os.O_RDWR)       # 터미널 창이 닫혀도 멈추지 않게
  for fd in (0, 1, 2):
    os.dup2(null, fd)

  def log(text):
    f.write(time.strftime('%H:%M:%S ') + text + '\n')
    f.flush()
    os.fsync(f.fileno())
  p = None
  try:
    log('시험 시작')
    if not stop_openpilot():
      log('결과: openpilot을 멈추지 못해 시험하지 않음')
      return
    sys.path[:0] = [ROOT, os.path.join(ROOT, 'opendbc_repo')]
    from panda import Panda
    p = Panda(cli=False)
    log('결과: ' + Diag(p, log).run())
  except BaseException as e:
    log(f'결과: 오류 {type(e).__name__}: {e}')
  finally:
    try:
      if p is not None:
        p.set_safety_mode(SILENT)
    except Exception as e:
      log(f'판다 끄기 오류 {e}')
    log('재부팅')
    f.close()
    os.system('sudo reboot')


if __name__ == '__main__':
  main()
