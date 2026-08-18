"""
전송 데몬 — systemd 전용 진입점

jetson_sender.py 의 sender_loop 만 실행한다.
jetson_sender.py 를 직접 실행하면 버전에 따라 테스트 모드로 빠져
더미 이미지를 반복 전송할 수 있으므로, 데몬은 이 파일로 띄운다.
"""

import asyncio
import logging
import signal

import jetson_sender as s

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)-7s %(message)s",
    datefmt="%H:%M:%S",
)


async def main():
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)

    s.log.info("전송 데몬 시작 → %s (스풀 %d건)", s.INGEST_URL, s.spool_depth())
    await s.sender_loop(stop)
    s.log.info("전송 데몬 종료 (스풀 %d건 남음)", s.spool_depth())


if __name__ == "__main__":
    asyncio.run(main())
