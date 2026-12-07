# ============================================================================
#  MAIN.PY — XE 2 BÁNH TỰ CÂN BẰNG BAYMAX (ESP32 DEVKIT V1 - MICROPYTHON)
#  Cấu trúc 5 phần rõ ràng (chỉ tách phần Web sang web_pid.py):
#    1. Cấu hình phần cứng & thông số PID
#    2. Điều khiển 2 động cơ bước (Timer 4000 Hz phát xung đồng bộ 2 bánh)
#    3. Đọc & hiệu chỉnh cảm biến MPU6050 (I2C 400 kHz, DLPF 20 Hz, +-1000 deg/s)
#    4. LED trạng thái trên công tắc (GPIO 18: CALIB nháy / BALANCE sáng)
#    5. Vòng lặp chính 200 Hz (Lọc bù -> An toàn -> KV/KPOS -> PID -> Motor -> Web)
# ============================================================================

import gc
import math
import struct
import micropython
from machine import Pin, I2C, Timer, freq as cpu_freq
from time import ticks_us, ticks_diff, ticks_ms, sleep_ms

try:
    cpu_freq(240000000)                     # Chạy ESP32 ở mức xung tối đa 240 MHz
except Exception:
    pass

# ================= 1. CẤU HÌNH PHẦN CỨNG & PID ==============
ENABLE_WEB = True                           # Đổi False nếu muốn tắt hẳn Wi-Fi Web

DIR1_PIN, STEP1_PIN = 14, 27
DIR2_PIN, STEP2_PIN = 25, 26
SDA_PIN,  SCL_PIN   = 21, 22
LED_PIN             = 18                    # LED công tắc (3-6V, tích hợp sẵn trở trong)

MICROSTEP     = 4                           # M0=0, M1=1, M2=0 -> 1/4 bước
STEPS_PER_REV = 200 * MICROSTEP             # 800 xung/vòng
INVERT_M1     = False
INVERT_M2     = True

GYRO_SIGN  = 1.0
ACC_Y_SIGN = -1.0                           # MPU6050 đặt úp mặt linh kiện xuống dưới
ACC_Z_SIGN = -1.0
ACC_WEIGHT = 0.005                          # Bộ lọc bù: tin 99.5% Gyro, 0.5% Gia tốc
ACC_GATE   = 0.15                           # Chỉ tin gia tốc khi |g| lệch norm_base < 0.15

DEFAULT_CFG = {
    "kp":   3.2,                            # KP_REV (độ cứng dựng xe)
    "ki":   0.40,                           # KI_REV
    "kd":   0.18,                           # KD_REV (giảm rung lắc)
    "kv":   1.2,                            # KV (phanh theo tốc độ)
    "kpos": 0.6,                            # KPOS (giữ vị trí bằng encoder ảo)
    "off":  0.0,                            # ANGLE_OFFSET (độ)
    "rps":  3.0,                            # MAX_REV_PER_SEC (vòng/giây)
    "acc":  18.0,                           # MAX_ACCEL_REV (vòng/giây^2)
    "base": None,                           # Góc cân bằng gốc lưu Flash (None = đo lúc khởi động)
    "nb":   0.90,                           # |g| nền thực đo (lưu cùng base)
}
cfg = dict(DEFAULT_CFG)

# Biến tính sẵn từ cfg (cập nhật mỗi khi Web chỉnh thông số)
kp_s = ki_s = kd_s = max_speed_s = max_accel_s = 0.0
base_target  = 0.0
target_angle = 0.0
norm_base    = 0.90
armed        = True
cur_angle    = 0.0
cur_norm     = 0.90
pos_rev      = 0.0


def apply_cfg():
    global kp_s, ki_s, kd_s, max_speed_s, max_accel_s, target_angle
    kp_s = cfg["kp"] * STEPS_PER_REV
    ki_s = cfg["ki"] * STEPS_PER_REV
    kd_s = cfg["kd"] * STEPS_PER_REV
    ms = cfg["rps"] * STEPS_PER_REV
    max_speed_s = float(MAX_STEP_HZ) if ms > MAX_STEP_HZ else ms
    max_accel_s = cfg["acc"] * STEPS_PER_REV
    target_angle = base_target + cfg["off"]


# ================= 2. ĐỘNG CƠ BƯỚC (TIMER 4000 Hz) ==========
# Dùng chung 1 bộ cộng pha cho cả 2 bánh -> luôn nhận đúng số xung cùng thời điểm
# Phát xung gọn trong 1 tick (~4-6 us > 1.9 us DRV8825) -> tuyến tính 100%, max 4.5 vòng/s
TICK_HZ     = 4000
MAX_STEP_HZ = 3600                          # Trần phát xung (4.5 vòng/giây ở 1/4 bước)
dir1 = Pin(DIR1_PIN, Pin.OUT, value=0)
dir2 = Pin(DIR2_PIN, Pin.OUT, value=0)
step1_pin = Pin(STEP1_PIN, Pin.OUT, value=0)
step2_pin = Pin(STEP2_PIN, Pin.OUT, value=0)

_s1, _s2 = step1_pin.value, step2_pin.value
_d1, _d2 = dir1.value, dir2.value

freq = 0
acc  = 0
_last_fwd = -1


@micropython.native
def step_isr(_t):
    global acc
    f = freq
    if f:
        a = acc + f
        if a >= TICK_HZ:
            _s1(1)
            _s2(1)
            a -= TICK_HZ
            _s1(1)
            _s2(1)
            _s1(0)
            _s2(0)
        acc = a


tick = Timer(0)


def start_timer():
    try:
        tick.init(freq=TICK_HZ, mode=Timer.PERIODIC, callback=step_isr, hard=True)
    except Exception:
        tick.init(freq=TICK_HZ, mode=Timer.PERIODIC, callback=step_isr)


def drive_motors(speed):
    global freq, _last_fwd
    f = int(-speed if speed < 0 else speed)
    if f < 20:
        freq = 0
        return
    if f > MAX_STEP_HZ:
        f = MAX_STEP_HZ
    fwd = 1 if speed >= 0 else 0
    if fwd != _last_fwd:
        _last_fwd = fwd
        _d1((1 - fwd) if INVERT_M1 else fwd)
        _d2((1 - fwd) if INVERT_M2 else fwd)
    freq = f


def stop_all():
    global freq
    freq = 0
    try:
        tick.deinit()
    except Exception:
        pass
    _s1(0)
    _s2(0)


# ================= 3. CẢM BIẾN MPU6050 (I2C) ================
MPU_ADDR = 0x68
i2c = I2C(0, scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=400000)

_mpu_buf   = bytearray(14)
_read_into = i2c.readfrom_mem_into
_unpack    = struct.unpack_from
_last_mpu  = (0.0, 0.0, -1.0, 0.0)
_fail_cnt  = 0


def start_mpu6050():
    i2c.writeto_mem(MPU_ADDR, 0x6B, b'\x00')    # Đánh thức cảm biến
    i2c.writeto_mem(MPU_ADDR, 0x1A, b'\x04')    # Bộ lọc thông thấp DLPF ~20 Hz
    i2c.writeto_mem(MPU_ADDR, 0x1B, b'\x10')    # Dải Gyro +-1000 deg/s (32.8 LSB/deg/s)
    i2c.writeto_mem(MPU_ADDR, 0x1C, b'\x00')    # Dải Accel +-2g (16384 LSB/g)


def read_mpu6050():
    global _last_mpu, _fail_cnt
    try:
        _read_into(MPU_ADDR, 0x3B, _mpu_buf)
    except OSError:
        _fail_cnt += 1
        if _fail_cnt > 8:
            raise
        try:
            start_mpu6050()
        except OSError:
            pass
        return _last_mpu
    _fail_cnt = 0
    ax, ay, az, _, gx, _, _ = _unpack('>7h', _mpu_buf)
    _last_mpu = (ax * 6.103515625e-5, ay * 6.103515625e-5, az * 6.103515625e-5, gx * 0.030487805)
    return _last_mpu


def calibrate_gyro():
    total = 0.0
    for i in range(400):
        total += read_mpu6050()[3]
        if i % 25 == 0:
            led_toggle()                    # Nháy ~6 Hz báo đang hiệu chuẩn
        sleep_ms(3)
    return total / 400.0


def calibrate_target():
    global norm_base
    t_ang = 0.0
    t_nrm = 0.0
    for i in range(200):
        if i % 20 == 0:
            led_toggle()
        ax, ay, az, _ = read_mpu6050()
        t_ang += math.atan2(ACC_Y_SIGN * ay, ACC_Z_SIGN * az) * 57.2957795
        t_nrm += math.sqrt(ax * ax + ay * ay + az * az)
        sleep_ms(5)
    norm_base = t_nrm / 200.0
    return t_ang / 200.0


# ================= 4. LED TRẠNG THÁI (GPIO 18) ==============
# CALIB: nháy nhanh | BALANCE: sáng liên tục | FAIL/STOP: nháy chậm 1 Hz
status_led = Pin(LED_PIN, Pin.OUT, value=0)
_led = status_led.value


def led_toggle():
    _led(1 - _led())


def led_wait(ms):
    for _ in range(ms // 100):
        led_toggle()
        sleep_ms(100)


# ================= 5. CHƯƠNG TRÌNH CHÍNH ====================
web = None


def _on_zero():
    global base_target, norm_base, pos_rev
    base_target = cur_angle
    norm_base = cur_norm
    pos_rev = 0.0
    cfg["base"] = base_target
    cfg["nb"] = norm_base
    cfg["off"] = 0.0
    apply_cfg()


def _on_arm(val):
    global armed
    armed = val
    if not armed:
        drive_motors(0)


try:
    if ENABLE_WEB:
        import web_pid
        web_pid.load_cfg(cfg, DEFAULT_CFG)
    apply_cfg()

    _led(1)                                 # Bắt đầu CALIB

    start_mpu6050()
    if ENABLE_WEB:
        web = web_pid.WebPID(cfg, DEFAULT_CFG, apply_cfg, _on_zero, _on_arm)

    print("1/2 Giu xe nam yen de hieu chinh gyro...")
    gyro_offset = calibrate_gyro()

    if cfg["base"] is not None:
        base_target = cfg["base"]
        norm_base = cfg["nb"]
        print("Dung goc can bang da luu Flash: base=%.2f off=%.2f" % (base_target, cfg["off"]))
    else:
        print("2/2 Giu xe dung THANG BANG trong 2 giay...")
        led_wait(2000)
        base_target = calibrate_target()
        cfg["base"] = base_target
        cfg["nb"] = norm_base
    apply_cfg()

    ax, ay, az, _ = read_mpu6050()
    angle = math.atan2(ACC_Y_SIGN * ay, ACC_Z_SIGN * az) * 57.2957795
    print("target=%.2f | norm_base=%.2f | ax=%.2f ay=%.2f az=%.2f" % (
        target_angle, norm_base, ax, ay, az))

    gc.collect()
    start_timer()
    _led(1)                                 # BALANCE: sáng liên tục
    print("San sang!")

    _tu = ticks_us
    _td = ticks_diff
    _atan2 = math.atan2
    _sqrt = math.sqrt
    _read = read_mpu6050
    _drive = drive_motors
    _rad2deg = 57.2957795
    _acc_w = ACC_WEIGHT
    _acc_g = ACC_GATE
    _ay_s = ACC_Y_SIGN
    _az_s = ACC_Z_SIGN
    _gy_s = GYRO_SIGN
    _nb = norm_base

    integral   = 0.0
    speed_cmd  = 0.0
    spd_lpf    = 0.0
    cur_norm   = norm_base
    cur_dt_ms  = 5.0
    last_time  = _tu()
    last_web   = ticks_ms()
    last_print = last_web

    while True:
        now = _tu()
        dt_us = _td(now, last_time)
        if dt_us < 5000:                            # Giữ nhịp chuẩn 200 Hz (5 ms)
            continue
        last_time = now
        dt = dt_us * 1e-6
        if dt > 0.05:
            dt = 0.005

        # 1. Đọc cảm biến MPU6050
        ax, ay, az, gx = _read()
        rate = _gy_s * (gx - gyro_offset)

        # 2. Bộ lọc bù tính góc Pitch
        acc_angle = _atan2(_ay_s * ay, _az_s * az) * _rad2deg
        norm = _sqrt(ax * ax + ay * ay + az * az)
        d_norm = norm - _nb
        if d_norm < 0.0:
            d_norm = -d_norm
        if d_norm < _acc_g:
            angle = (1.0 - _acc_w) * (angle + rate * dt) + _acc_w * acc_angle
        else:
            angle = angle + rate * dt

        cur_angle = angle
        cur_norm  = norm
        cur_dt_ms = dt * 1000.0

        # 3. An toàn: Tắt từ Web hoặc ngã quá 35 độ -> dừng motor + LED nháy chậm
        raw_err = angle - target_angle
        if (not armed) or raw_err > 35.0 or raw_err < -35.0:
            speed_cmd = 0.0
            spd_lpf   = 0.0
            pos_rev   = 0.0
            integral  = 0.0
            _drive(0)
            _led((ticks_ms() // 500) & 1)           # FAIL/STOP: nháy 1 Hz
        else:
            _led(1)                                 # BALANCE: sáng liên tục

            # 4. Vòng ngoài phanh chống trôi (KV) + giữ vị trí encoder ảo (KPOS)
            spd_rev = speed_cmd / STEPS_PER_REV
            spd_lpf = 0.90 * spd_lpf + 0.10 * spd_rev
            pos_rev += spd_rev * dt
            if pos_rev > 2.5:
                pos_rev = 2.5
            elif pos_rev < -2.5:
                pos_rev = -2.5
            trim = cfg["kv"] * spd_lpf + cfg["kpos"] * pos_rev
            if trim > 5.0:
                trim = 5.0
            elif trim < -5.0:
                trim = -5.0
            error = angle - (target_angle - trim)

            # 5. Bộ điều khiển PID -> tốc độ (bước/giây)
            integral += error * dt
            if integral > 20.0:
                integral = 20.0
            elif integral < -20.0:
                integral = -20.0

            output = kp_s * error + ki_s * integral + kd_s * rate
            ms = max_speed_s
            if output > ms:
                output = ms
            elif output < -ms:
                output = -ms

            # 6. Giới hạn gia tốc chống mất bước
            mc = max_accel_s * dt
            hi_s = speed_cmd + mc
            lo_s = speed_cmd - mc
            if output > hi_s:
                speed_cmd = hi_s
            elif output < lo_s:
                speed_cmd = lo_s
            else:
                speed_cmd = output

            # 7. Xuất lệnh ra 2 động cơ bước
            _drive(speed_cmd)

        # 8. Kiểm tra Web chỉnh PID (non-blocking mỗi 50 ms)
        ms_now = ticks_ms()
        if web is not None and _td(ms_now, last_web) >= 50:
            last_web = ms_now
            web.poll(angle, target_angle, speed_cmd, cur_norm, cur_dt_ms, armed)

        if _td(ms_now, last_print) > 500:
            last_print = ms_now
            print("a=%.2f t=%.2f spd=%.0f dt=%.1fms" % (angle, target_angle, speed_cmd, cur_dt_ms))
finally:
    stop_all()
    _led(0)
    if web is not None:
        web.close()
