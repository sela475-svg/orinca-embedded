"""
현장 설정 및 센서 읽기

수집 서버가 temperature_c 등을 필수로 요구하므로, 젯슨이 보내지 않은 필드를
파이가 채워 넣는다. 센서는 파이에 붙이는 것이 자연스럽다 —
파이는 항상 켜져 있고 GPIO/I2C 를 쓰기 때문이다.

site.json 예시 (waildscope 폴더에 두거나 SITE_CONFIG 로 경로 지정):

    {
      "latitude": 35.336867,
      "longitude": 127.731810,
      "sensor": "none"
    }

sensor 값
    "none"     센서 미장착
    "bme280"   온도+습도+기압, I2C — 권장
    "sht31"    온도+습도, I2C
    "dht22"    온도+습도, 1-wire (저렴하지만 읽기 실패가 잦다)
    "dht11"    온도+습도, 1-wire (dht_pin 으로 GPIO 지정, 예 "D27")

좌표에 대하여
    고정 설치 카메라라면 측량한 좌표를 설정에 넣는 것이 정당한 실제 데이터다.
    GPS 모듈이 없어도 위치는 변하지 않으므로 문제가 없다.

온습도에 대하여
    이건 다르다. 센서가 없으면 실제 값을 알 방법이 없고, 임의의 숫자를 넣으면
    야생동물 관측 데이터셋이 오염된다. 나중에 "이 종은 18도에서 주로 관측됨"
    같은 분석이 전부 틀어진다.

    그래서 센서가 없으면 이 모듈은 None 을 반환하고, 파이프라인 점검용으로
    값이 필요할 때만 환경변수로 명시적으로 허용한다.

        export ALLOW_PLACEHOLDER_SENSOR=1

    이 경우 매 요청마다 경고 로그가 남는다. 운영에서는 절대 켜지 않는다.
"""

import json
import time
import logging
import os

log = logging.getLogger("orincar.sensors")

SITE_CONFIG = os.environ.get("SITE_CONFIG", "site.json")
ALLOW_PLACEHOLDER = os.environ.get("ALLOW_PLACEHOLDER_SENSOR", "") == "1"

PLACEHOLDER_TEMP = 18.0
PLACEHOLDER_HUMIDITY = 70.0

_site = None
_sensor = None
_warned = False


def load_site() -> dict:
    global _site
    if _site is not None:
        return _site
    if os.path.exists(SITE_CONFIG):
        with open(SITE_CONFIG, "r", encoding="utf-8") as f:
            _site = json.load(f)
    else:
        log.warning("%s 없음 — 좌표를 채울 수 없습니다", SITE_CONFIG)
        _site = {}
    return _site


# ---------------------------------------------------------------------------
# 최근 실측값 캐시
#   DHT 는 읽기 실패가 잦다. 한 번 실패했다고 임시값(18.0/70.0)을 보내면
#   실제와 동떨어진 데이터가 서버에 쌓인다. 직전 실측값이 훨씬 정확하므로
#   SENSOR_MAX_STALE 안이면 그것을 쓴다.
# ---------------------------------------------------------------------------
CACHE_PATH = os.environ.get("SENSOR_CACHE", "")
MAX_STALE = float(os.environ.get("SENSOR_MAX_STALE", "1800"))

# 센서를 끝내 읽지 못했을 때 보낼 값.
#   수집 서버가 온습도를 필수로 요구하므로 필드를 비우면 업로드가 거부된다.
#   그렇다고 그럴듯한 숫자(18.0 같은)를 넣으면 관측 데이터가 오염된다.
#   -999 처럼 실측일 수 없는 값을 쓰면 둘 다 피할 수 있다 —
#   업로드는 통과하고, 분석에서는 걸러낼 수 있다.
# 빈 값으로 두면 예전처럼 None(필드 누락)을 반환한다.
_fv = os.environ.get("SENSOR_FAIL_VALUE", "-999")
SENSOR_FAIL_VALUE = float(_fv) if _fv.strip() != "" else None


def _save_cache(temp: float, hum: float) -> None:
    if not CACHE_PATH:
        return
    try:
        os.makedirs(os.path.dirname(CACHE_PATH), exist_ok=True)
        tmp = CACHE_PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"temperature_c": round(temp, 1),
                       "humidity_percent": round(hum, 1),
                       "ts": time.time()}, f)
        os.replace(tmp, CACHE_PATH)      # 원자적 교체 — 읽는 쪽이 깨진 파일을 보지 않는다
    except Exception as e:
        log.debug("센서 캐시 저장 실패: %s", e)


def _load_cache() -> tuple[float, float, float] | None:
    """(온도, 습도, 경과초) — 없거나 너무 오래됐으면 None."""
    if not CACHE_PATH:
        return None
    try:
        with open(CACHE_PATH) as f:
            d = json.load(f)
        age = time.time() - float(d["ts"])
        if age > MAX_STALE:
            return None
        return float(d["temperature_c"]), float(d["humidity_percent"]), age
    except Exception:
        return None


# ---------------------------------------------------------------------------
# 센서
# ---------------------------------------------------------------------------
def _init_sensor():
    """설정에 맞는 센서를 초기화한다. 실패하면 None."""
    global _sensor
    if _sensor is not None:
        return _sensor

    kind = load_site().get("sensor", "none")
    if kind == "none":
        _sensor = ("none", None)
        return _sensor

    try:
        if kind == "bme280":
            # pip install adafruit-circuitpython-bme280 adafruit-blinka
            import board
            import adafruit_bme280.advanced as bme280
            dev = bme280.Adafruit_BME280_I2C(board.I2C())
            _sensor = ("bme280", dev)

        elif kind == "sht31":
            # pip install adafruit-circuitpython-sht31d adafruit-blinka
            import board
            import adafruit_sht31d
            dev = adafruit_sht31d.SHT31D(board.I2C())
            _sensor = ("sht31", dev)

        elif kind in ("dht22", "dht11"):
            # pip install adafruit-circuitpython-dht
            import board
            import adafruit_dht
            pin = getattr(board, load_site().get("dht_pin", "D4"))
            cls = adafruit_dht.DHT22 if kind == "dht22" else adafruit_dht.DHT11
            # use_pulseio=False: pulseio 를 쓰면 libgpiod_pulsein 헬퍼 프로세스가
            # 뜨는데, 스크립트가 죽어도 살아남아 GPIO 를 계속 점유한다(고아 프로세스).
            # 그러면 다음 실행이 EBUSY 로 실패한다. 비트뱅 방식이 안전하다.
            _sensor = (kind, cls(pin, use_pulseio=False))

        else:
            log.error("알 수 없는 센서 종류: %s", kind)
            _sensor = ("none", None)

        if _sensor[1] is not None:
            log.info("센서 초기화: %s", kind)

    except Exception as e:
        log.error("센서 초기화 실패 (%s): %s", kind, e)
        _sensor = ("none", None)

    return _sensor


def _fail_value(reason: str) -> tuple[float | None, float | None]:
    """
    센서를 못 읽었을 때 무엇을 보낼지 결정한다.
    SENSOR_FAIL_VALUE 가 설정돼 있으면 그 값(기본 -999)을, 비어 있으면 None.
    """
    if SENSOR_FAIL_VALUE is None:
        return None, None
    log.error("온습도 실패값 %.0f 전송 (%s) — 실측이 아니며 분석에서 걸러야 한다",
              SENSOR_FAIL_VALUE, reason)
    return SENSOR_FAIL_VALUE, SENSOR_FAIL_VALUE


def read_climate() -> tuple[float | None, float | None]:
    """
    (온도 °C, 습도 %) 를 반환한다. 읽을 수 없으면 (None, None).
    """
    global _warned
    kind, dev = _init_sensor()

    if dev is not None:
        try:
            if kind == "bme280":
                return round(dev.temperature, 1), round(dev.relative_humidity, 1)
            if kind == "sht31":
                return round(dev.temperature, 1), round(dev.relative_humidity, 1)
            if kind in ("dht22", "dht11"):
                # DHT 계열은 읽기 실패가 흔하다. 몇 번 다시 시도한다.
                # 센서 자체가 2초에 한 번만 갱신되므로 간격을 둬야 한다.
                for i in range(3):
                    try:
                        t, h = dev.temperature, dev.humidity
                        if t is not None and h is not None:
                            _save_cache(t, h)
                            return round(t, 1), round(h, 1)
                    except RuntimeError:
                        pass          # 타이밍 실패 — 정상적으로 발생한다
                    if i < 2:
                        time.sleep(2.1)
                # 실패했어도 최근 실측값이 있으면 그것을 쓴다(임시값보다 정확하다)
                c = _load_cache()
                if c is not None:
                    log.warning("%s 읽기 실패 — 최근 실측값 사용 (%.0f초 전)",
                                kind.upper(), c[2])
                    return c[0], c[1]
                log.warning("%s 읽기 실패", kind.upper())
                return _fail_value("읽기 실패")
        except Exception as e:
            log.warning("센서 읽기 실패 (%s): %s", kind, e)
            return _fail_value(f"읽기 오류 {type(e).__name__}")

    # 센서 없음
    if ALLOW_PLACEHOLDER:
        if not _warned:
            log.warning("=" * 62)
            log.warning("ALLOW_PLACEHOLDER_SENSOR=1 — 임시 온습도 값을 전송합니다")
            log.warning("실제 측정값이 아닙니다. 파이프라인 점검 용도로만 쓰세요.")
            log.warning("=" * 62)
            _warned = True
        log.warning("임시값 사용 temp=%.1f humidity=%.1f",
                    PLACEHOLDER_TEMP, PLACEHOLDER_HUMIDITY)
        return PLACEHOLDER_TEMP, PLACEHOLDER_HUMIDITY

    return _fail_value("센서 미장착" if kind == "none" else "센서 초기화 실패")


def read_location() -> tuple[float | None, float | None]:
    """
    (위도, 경도). 고정 설치이므로 site.json 의 측량값을 그대로 쓴다.
    이동 카메라라면 여기에 GPS 모듈 읽기를 넣는다.
    """
    s = load_site()
    lat, lon = s.get("latitude"), s.get("longitude")
    if lat is None or lon is None:
        return None, None
    return float(lat), float(lon)


def fill_missing(fields: dict) -> dict:
    """
    젯슨이 보내지 않은 필드를 채운다. 이미 값이 있으면 건드리지 않는다.
    젯슨에 센서가 붙어 있다면 그 값이 우선이다.
    """
    out = dict(fields)

    if out.get("latitude") is None or out.get("longitude") is None:
        lat, lon = read_location()
        if lat is not None:
            out.setdefault("latitude", lat)
            out.setdefault("longitude", lon)
            if out.get("latitude") is None:
                out["latitude"], out["longitude"] = lat, lon

    if out.get("temperature_c") is None or out.get("humidity_percent") is None:
        t, h = read_climate()
        if t is not None:
            if out.get("temperature_c") is None:
                out["temperature_c"] = t
            if out.get("humidity_percent") is None:
                out["humidity_percent"] = h

    return out


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO,
                        format="%(levelname)-7s %(message)s")
    print(f"설정 파일: {SITE_CONFIG}")
    print(f"내용      : {load_site()}")
    print(f"임시값 허용: {ALLOW_PLACEHOLDER}")
    print()
    lat, lon = read_location()
    t, h = read_climate()
    print(f"좌표  : {lat}, {lon}")
    print(f"온습도: {t} °C, {h} %")
    print()
    if t is None:
        print("온습도를 읽을 수 없습니다. 서버가 temperature_c 를 필수로 요구하므로")
        print("센서를 장착하거나, 점검용으로 ALLOW_PLACEHOLDER_SENSOR=1 을 켜세요.")
