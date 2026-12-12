from machine import Pin, PWM, I2C, SoftI2C
import time
import gc

# ==========================================
# 1. KHỞI TẠO PHẦN CỨNG
# ==========================================
PWM_FREQ = 500              # Giữ nguyên tần số đã tune

ena = PWM(Pin(14), freq=PWM_FREQ)
enb = PWM(Pin(32), freq=PWM_FREQ)
ena.duty_u16(0)
enb.duty_u16(0)

in1 = Pin(27, Pin.OUT, value=0)
in2 = Pin(26, Pin.OUT, value=0)
in3 = Pin(25, Pin.OUT, value=0)
in4 = Pin(33, Pin.OUT, value=0)

# Đổi thành True cho bên bánh nào quay LÙI lúc xe vừa báo XUAT PHAT
INVERT_LEFT = False
INVERT_RIGHT = False

# Cảm biến MPU6050 (SCL=22, SDA=21): ưu tiên I2C phần cứng, lỗi thì rơi về SoftI2C
try:
    i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
except Exception:
    i2c = SoftI2C(scl=Pin(22), sda=Pin(21), freq=400000)

addr = 0x68
mpu_ok = False
try:
    i2c.writeto_mem(addr, 0x6B, b'\x01')   # Thoát sleep, dùng PLL theo gyro X
    i2c.writeto_mem(addr, 0x1A, b'\x03')   # Lọc thông thấp ~44Hz
    i2c.writeto_mem(addr, 0x1B, b'\x00')   # Thang đo ±250 dps => 131 LSB/(độ/s)
    mpu_ok = True
except OSError:
    print("CANH BAO: Chua ket noi MPU6050 (SCL=22, SDA=21)")

# Cụm LED 7 thanh đôi 74HC595 (DATA=23, CLK=13, LATCH=5)
led_data = Pin(23, Pin.OUT, value=0)
led_clk = Pin(13, Pin.OUT, value=0)
led_latch = Pin(5, Pin.OUT, value=0)

# Cấu hình phần cứng module LED 7 thanh:
LED_COMMON_ANODE = True      # True = Anot chung (mức 0 sáng - chuẩn module 74HC595); False = Catot chung
LED_REVERSE_BITS = False     # Đổi thành True nếu các thanh trên 1 số bị đảo ngược (Q0..Q7 <-> DP..A)
LED_SWAP_DIGITS = False      # Đổi thành True nếu hàng chục và hàng đơn vị bị đảo trái/phải

# Bảng mã chuẩn bit: DP-G-F-E-D-C-B-A (0..9)
SEG_CODE = (0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F)
_last_led_val = -1

# Cảm biến dò line 5 mắt TCRT5000L (từ Trái sang Phải: L2, L1, M, R1, R2)
sensor_pins = [19, 18, 17, 16, 4]
sensors = [Pin(p, Pin.IN) for p in sensor_pins]

# Cố định mức logic của vạch đen (True = cảm biến trả về 1 khi gặp màu đen; đổi False nếu ngược lại)
line_detected = True
DEBUG_PRINT = False

# ==========================================
# 2. THÔNG SỐ
# ==========================================
# --- Chu kỳ vòng lặp ---
LOOP_PERIOD_US = 2500        # Vòng điều khiển cố định ~400Hz
IMU_PERIOD_US = 8000         # Cập nhật yaw mỗi ~8ms

# --- Đích đến (Vạch ngang + bắt lệch pha 2 biên & MPU6050) ---
TARGET_LAPS = 0              # 0 = đếm vòng và chạy liên tục không dừng
CROSS_PHASE_WINDOW_MS = 80   # Cho phép mắt biên L2 và R2 chạm vạch ngang lệch nhau tối đa 80ms
MIN_LAP_TIME_MS = 5000       # Thời gian tối thiểu của 1 vòng (chỉnh bằng ~60% thời gian 1 vòng thực tế)
MIN_LAP_TURN_DEG = 260.0     # Tổng góc đã cua tối thiểu trong 1 vòng kín (lọc bỏ ngã tư thường)

# --- Khởi động êm (Soft-start) ---
SOFT_START_MS = 450
SOFT_START_MIN_SCALE = 0.50

# --- Tốc độ ---
straight_speed = 25          # Tốc độ đường thẳng & lúc đi qua khoảng trắng xuất phát
curve_speed = 14             # Tốc độ khi chạm mắt phụ & băng qua vạch ngang
sharp_curve_speed = 11       # Tốc độ nền khi ôm cua sâu
CURVE_BRAKE_PWM = 130
CURVE_BRAKE_MS = 0
ACCEL_RATE = 1200.0

# --- Góc vuông 90 độ ---
ENABLE_90_TURN = True
BRAKE_90_MS = 10
CREEP_90_SPEED = 100
CREEP_90_MS = 15
TURN_FAST_SPEED = 160
TURN_SLOW_SPEED = 145
SPIN_BRAKE_MS = 20
TURN_90_TIMEOUT_MS = 900
TURN_90_COOLDOWN_MS = 250
CORNER_CONFIRM_FRAMES = 16   # ~40ms để chờ kiểm tra xem mắt biên đối diện có chạm vạch ngang không

# --- Mất line ---
GAP_STRAIGHT_MS = 35
LOST_TIMEOUT_MS = 0

# --- PID ---
Kp = 200.0
Ki = 0.0
Kd = 130.0
D_FILTER_ALPHA = 0.25
INTEGRAL_LIMIT = 0.5

max_speed = 90
min_speed = -50
left_trim = 0
right_trim = 0

# --- Motor ---
REVERSE_DEADTIME_MS = 10
GYRO_DEADBAND = 0.6

# ==========================================
# 3. BIẾN TRẠNG THÁI
# ==========================================
weights = [-5.5, -0.35, 0.0, 0.35, 5.5]
last_error = 0.0
last_turn_dir = 1
integral = 0.0
d_filt = 0.0
pid_valid = False
current_base = float(straight_speed)
was_centered = True
corner_confirm_count = 0
last_90_turn_ms = 0
debug_last_ms = 0

# Trạng thái Xuất phát (khoảng trắng) & Bắt lệch pha vạch ngang
waiting_start_line = True
last_l2_ms = -10000
last_r2_ms = -10000

is_lost = False
lost_since_ms = 0

_last_dir_l = 0
_last_dir_r = 0
_soft_start_active = False
_launch_ms = 0

lap_count = 0
last_lap_ms = 0
yaw_deg = 0.0
total_turn_deg = 0.0
gyro_z_offset = 0.0
last_imu_us = 0
last_pid_us = 0

_gbuf = bytearray(2)


# ==========================================
# 4. CÁC HÀM TIỆN ÍCH, LED, IMU
# ==========================================
def _shift_byte(byte_val):
    if LED_COMMON_ANODE:
        byte_val = (~byte_val) & 0xFF

    if LED_REVERSE_BITS:
        for i in range(8):
            led_clk.value(0)
            led_data.value((byte_val >> i) & 1)
            led_clk.value(1)
    else:
        for i in range(7, -1, -1):
            led_clk.value(0)
            led_data.value((byte_val >> i) & 1)
            led_clk.value(1)
    led_clk.value(0)


def show_led_number(num, force=False):
    global _last_led_val
    num = max(0, min(99, int(num)))
    if not force and num == _last_led_val:
        return
    _last_led_val = num

    tens = SEG_CODE[num // 10]
    ones = SEG_CODE[num % 10]

    led_latch.value(0)
    if LED_SWAP_DIGITS:
        _shift_byte(tens)
        _shift_byte(ones)
    else:
        _shift_byte(ones)
        _shift_byte(tens)
    led_latch.value(1)
    led_latch.value(0)


def constrain(value, min_value, max_value):
    return max(min_value, min(value, max_value))


def check_start_sensors():
    raw = [p.value() for p in sensors]
    s = [1 if v == line_detected else 0 for v in raw]
    print("Khoi dong - Raw:", raw, "| Trang thai vach:", s, "(MPU6050 =", mpu_ok, ")")
    if sum(s) == 0:
        print("San sang: Xe dang o khoang trang xuat phat, se chay thang de bat line.")
    else:
        print("San sang: Xe da nam tren vach line.")


def read_gyro_z():
    i2c.readfrom_mem_into(addr, 0x47, _gbuf)
    v = (_gbuf[0] << 8) | _gbuf[1]
    if v & 0x8000:
        v -= 65536
    return v / 131.0


def mark_start_origin():
    global yaw_deg, total_turn_deg, gyro_z_offset, last_imu_us, lap_count
    yaw_deg = 0.0
    total_turn_deg = 0.0
    lap_count = 0

    if not mpu_ok:
        return

    try:
        total_gz = 0.0
        samples = 100
        for _ in range(samples):
            total_gz += read_gyro_z()
            time.sleep_ms(5)

        gyro_z_offset = total_gz / samples
        last_imu_us = time.ticks_us()
    except OSError:
        print("CANH BAO: Loi I2C khi hieu chuan MPU6050")


def update_yaw():
    global yaw_deg, total_turn_deg, last_imu_us
    if not mpu_ok:
        return

    now = time.ticks_us()
    dt = time.ticks_diff(now, last_imu_us) / 1000000.0
    last_imu_us = now
    if 0 < dt < 0.5:
        try:
            gz = read_gyro_z() - gyro_z_offset
            if abs(gz) > GYRO_DEADBAND:
                delta = gz * dt
                yaw_deg += delta
                total_turn_deg += abs(delta)
        except OSError:
            pass


def is_full_lap_completed():
    if not mpu_ok:
        return True
    heading_diff = abs(((yaw_deg + 180.0) % 360.0) - 180.0)
    return (total_turn_deg >= MIN_LAP_TURN_DEG) and (heading_diff < 35.0)


def wait_ms(ms):
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        update_yaw()
        time.sleep_ms(2)


# ==========================================
# 5. ĐIỀU KHIỂN ĐỘNG CƠ
# ==========================================
def speed_to_duty(speed):
    return int(constrain(abs(speed), 0, 255) * 65535 / 255)


def map_pwm(speed):
    if -10.0 < speed < 10.0:
        return 0.0
    min_pwm = 80.0
    max_pwm = 255.0
    sign = 1.0 if speed > 0 else -1.0
    mag = min(255.0, abs(speed))
    return sign * (min_pwm + (mag - 10.0) * (max_pwm - min_pwm) / (255.0 - 10.0))


def set_motor(left_speed, right_speed):
    global _last_dir_l, _last_dir_r, _soft_start_active

    if INVERT_LEFT:
        left_speed = -left_speed
    if INVERT_RIGHT:
        right_speed = -right_speed

    left_pwm = map_pwm(left_speed)
    right_pwm = map_pwm(right_speed)

    if _soft_start_active:
        elapsed = time.ticks_diff(time.ticks_ms(), _launch_ms)
        if elapsed >= SOFT_START_MS:
            _soft_start_active = False
        else:
            if elapsed < 0:
                elapsed = 0
            scale = SOFT_START_MIN_SCALE + (1.0 - SOFT_START_MIN_SCALE) * (elapsed / SOFT_START_MS)
            left_pwm *= scale
            right_pwm *= scale

    new_dir_l = 1 if left_pwm > 0 else (-1 if left_pwm < 0 else 0)
    new_dir_r = 1 if right_pwm > 0 else (-1 if right_pwm < 0 else 0)

    if _last_dir_l * new_dir_l < 0 or _last_dir_r * new_dir_r < 0:
        ena.duty_u16(0)
        enb.duty_u16(0)
        in1.value(0)
        in2.value(0)
        in3.value(0)
        in4.value(0)
        _last_dir_l = 0
        _last_dir_r = 0
        time.sleep_ms(REVERSE_DEADTIME_MS)

    if new_dir_l != _last_dir_l:
        in1.value(1 if new_dir_l > 0 else 0)
        in2.value(1 if new_dir_l < 0 else 0)
        _last_dir_l = new_dir_l
    ena.duty_u16(speed_to_duty(left_pwm))

    if new_dir_r != _last_dir_r:
        in3.value(1 if new_dir_r > 0 else 0)
        in4.value(1 if new_dir_r < 0 else 0)
        _last_dir_r = new_dir_r
    enb.duty_u16(speed_to_duty(right_pwm))


def spin(direction, speed):
    if direction < 0:
        set_motor(-speed, speed)
    else:
        set_motor(speed, -speed)


def execute_90_turn(direction):
    global last_error, last_turn_dir, integral, current_base, was_centered, last_90_turn_ms
    global pid_valid, d_filt, is_lost, _soft_start_active, last_l2_ms, last_r2_ms

    _soft_start_active = False
    last_turn_dir = direction

    set_motor(-120, -120)
    wait_ms(BRAKE_90_MS)

    if CREEP_90_MS > 0:
        set_motor(CREEP_90_SPEED + left_trim, CREEP_90_SPEED + right_trim)
        wait_ms(CREEP_90_MS)

    turn_start_yaw = yaw_deg
    early_sensor = sensors[1] if direction < 0 else sensors[3]
    spin(direction, TURN_FAST_SPEED)

    start_turn = time.ticks_ms()
    blind_ms = 80 if mpu_ok else 180
    while time.ticks_diff(time.ticks_ms(), start_turn) < blind_ms:
        update_yaw()
        time.sleep_ms(3)

    slowed_down = False
    while time.ticks_diff(time.ticks_ms(), start_turn) < TURN_90_TIMEOUT_MS:
        update_yaw()
        turned_angle = abs(yaw_deg - turn_start_yaw) if mpu_ok else 0.0

        can_detect_new_line = (turned_angle >= 35.0) if mpu_ok else True

        if can_detect_new_line and not slowed_down and (
            turned_angle >= 55.0 or early_sensor.value() == line_detected
        ):
            slowed_down = True
            spin(direction, TURN_SLOW_SPEED)

        if can_detect_new_line and sensors[2].value() == line_detected:
            break
        time.sleep_ms(2)

    spin(-direction, TURN_SLOW_SPEED)
    wait_ms(SPIN_BRAKE_MS)

    integral = 0.0
    last_error = 0.0
    d_filt = 0.0
    pid_valid = False
    is_lost = False
    was_centered = True
    current_base = float(curve_speed)
    last_90_turn_ms = time.ticks_ms()
    last_l2_ms = -10000
    last_r2_ms = -10000
    gc.collect()


# ==========================================
# 6. BƯỚC ĐIỀU KHIỂN CHÍNH
# ==========================================
def pid_step():
    global last_error, last_turn_dir, integral, lap_count, last_lap_ms
    global corner_confirm_count, current_base, was_centered, debug_last_ms
    global pid_valid, d_filt, last_pid_us, is_lost, lost_since_ms
    global waiting_start_line, last_l2_ms, last_r2_ms, yaw_deg, total_turn_deg

    now_us = time.ticks_us()
    dt = time.ticks_diff(now_us, last_pid_us) / 1000000.0
    last_pid_us = now_us
    if dt < 0.001:
        dt = 0.001
    elif dt > 0.05:
        dt = 0.05

    if time.ticks_diff(now_us, last_imu_us) >= IMU_PERIOD_US:
        update_yaw()

    now_ms = time.ticks_ms()
    s = [1 if p.value() == line_detected else 0 for p in sensors]
    active_count = sum(s)

    # 0. GIAI ĐOẠN XUẤT PHÁT QUA KHOẢNG TRẮNG (00000) -> GIỮ BỘ ĐẾM Ở 0
    if waiting_start_line:
        if active_count == 0:
            lap_count = 0
            show_led_number(0)
            set_motor(straight_speed + left_trim, straight_speed + right_trim)
            return True
        else:
            waiting_start_line = False
            lap_count = 0
            show_led_number(0, force=True)
            yaw_deg = 0.0
            total_turn_deg = 0.0
            last_lap_ms = now_ms
            pid_valid = False
            print("DA BAT LINE - BAT DAU VONG CHAY (LED = 00)!")

    if active_count > 0:
        is_lost = False

    # 1. VẠCH NGANG CHỮ THẬP (+) BẮT LỆCH PHA 2 BIÊN (L2 & R2) + LỌC VÒNG MPU6050
    if s[0] == 1:
        last_l2_ms = now_ms
    if s[4] == 1:
        last_r2_ms = now_ms

    l2_recent = time.ticks_diff(now_ms, last_l2_ms) <= CROSS_PHASE_WINDOW_MS
    r2_recent = time.ticks_diff(now_ms, last_r2_ms) <= CROSS_PHASE_WINDOW_MS
    in_90_cooldown = time.ticks_diff(now_ms, last_90_turn_ms) <= TURN_90_COOLDOWN_MS

    # Cả 2 mắt biên đều chạm vạch ngang trong vòng 80ms và cụm mắt giữa vẫn đang trên line
    if not in_90_cooldown and l2_recent and r2_recent and (s[1] == 1 or s[2] == 1 or s[3] == 1):
        corner_confirm_count = 0
        pid_valid = False

        if time.ticks_diff(now_ms, last_lap_ms) > MIN_LAP_TIME_MS and is_full_lap_completed():
            lap_count += 1
            last_lap_ms = now_ms
            total_turn_deg = 0.0
            show_led_number(lap_count, force=True)
            print("QUA VACH DICH (+) - HOAN THANH VONG:", lap_count)

            if TARGET_LAPS > 0 and lap_count >= TARGET_LAPS:
                set_motor(0, 0)
                print("DA TOI DICH MUC TIEU - DUNG XE!")
                return False

        # Băng thẳng qua vạch ngang (cả vạch đích lẫn ngã tư thường giữa đường)
        current_base = float(curve_speed)
        set_motor(curve_speed + left_trim, curve_speed + right_trim)
        return True

    # 2. GÓC VUÔNG 90 ĐỘ
    can_turn_90 = (
        ENABLE_90_TURN
        and was_centered
        and not in_90_cooldown
    )
    if can_turn_90 and s[0] and s[1] and s[2] and not s[3] and not s[4]:
        corner_confirm_count += 1
        if corner_confirm_count >= CORNER_CONFIRM_FRAMES:
            corner_confirm_count = 0
            execute_90_turn(-1)
            return True
    elif can_turn_90 and s[4] and s[3] and s[2] and not s[1] and not s[0]:
        corner_confirm_count += 1
        if corner_confirm_count >= CORNER_CONFIRM_FRAMES:
            corner_confirm_count = 0
            execute_90_turn(1)
            return True
    else:
        corner_confirm_count = 0

    # 3. MẤT LINE TRONG LÚC ĐANG CHẠY (00000)
    if active_count == 0:
        pid_valid = False
        was_centered = False
        if not is_lost:
            is_lost = True
            lost_since_ms = now_ms
        lost_ms = time.ticks_diff(now_ms, lost_since_ms)

        if LOST_TIMEOUT_MS > 0 and lost_ms > LOST_TIMEOUT_MS:
            set_motor(0, 0)
            print("MAT LINE QUA LAU - DUNG XE!")
            return False

        if lost_ms < GAP_STRAIGHT_MS and abs(last_error) < 0.5:
            set_motor(curve_speed + left_trim, curve_speed + right_trim)
        elif last_turn_dir > 0:
            set_motor(max_speed, min_speed)
        else:
            set_motor(min_speed, max_speed)
        current_base = float(sharp_curve_speed)
        return True

    if was_centered and s[2] == 0:
        was_centered = False
        if CURVE_BRAKE_MS > 0:
            set_motor(-CURVE_BRAKE_PWM, -CURVE_BRAKE_PWM)
            time.sleep_ms(CURVE_BRAKE_MS)
        current_base = float(sharp_curve_speed)
    elif s[2] == 1 and active_count == 1:
        was_centered = True

    # 4. GIAO LỘ RỘNG (4 mắt) & ĐỈNH CHỮ V
    if s[0] == 1 and s[4] == 1:
        if active_count == 4:
            pid_valid = False
            set_motor(curve_speed + left_trim, curve_speed + right_trim)
            return True
        left_weight = s[0] + s[1]
        right_weight = s[3] + s[4]
        if right_weight > left_weight:
            last_turn_dir = 1
        elif left_weight > right_weight:
            last_turn_dir = -1
        error = last_turn_dir * 5.5
    else:
        sum_weight = 0.0
        for i in range(5):
            if s[i]:
                sum_weight += weights[i]
        error = sum_weight / active_count
        if error >= 0.35:
            last_turn_dir = 1
        elif error <= -0.35:
            last_turn_dir = -1

    abs_err = abs(error)
    if abs_err < 0.3:
        target_base = float(straight_speed)
    elif abs_err <= 2.5:
        target_base = float(curve_speed)
    else:
        target_base = float(sharp_curve_speed)

    if target_base < current_base:
        current_base = target_base
    else:
        current_base = min(target_base, current_base + ACCEL_RATE * dt)

    # 5. PID
    if error == 0.0 or error * last_error < 0:
        integral = 0.0
    integral = constrain(integral + error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)

    if error == 0.0:
        d_filt = 0.0
        pid_valid = True
    elif pid_valid:
        d_raw = (error - last_error) / dt
        d_filt += D_FILTER_ALPHA * (d_raw - d_filt)
        d_filt = constrain(d_filt, -2.5, 2.5)
    else:
        d_filt = 0.0
        pid_valid = True
    last_error = error

    p_term = Kp * error
    d_term = Kd * d_filt
    if error != 0.0 and (p_term * d_term < 0.0):
        max_brake = abs(p_term) * 0.75
        d_term = constrain(d_term, -max_brake, max_brake)

    pid_value = p_term + Ki * integral + d_term

    left_speed = constrain(current_base + left_trim + pid_value, min_speed, max_speed)
    right_speed = constrain(current_base + right_trim - pid_value, min_speed, max_speed)

    set_motor(left_speed, right_speed)

    if DEBUG_PRINT and time.ticks_diff(now_ms, debug_last_ms) >= 200:
        debug_last_ms = now_ms
        print("s:", s, "yaw:", round(yaw_deg, 1), "turn:", round(total_turn_deg, 0))
    return True


# ==========================================
# 7. KHỞI ĐỘNG & CHẠY ĐẾM VÒNG
# ==========================================
def main():
    global last_lap_ms, last_pid_us, last_imu_us
    global _soft_start_active, _launch_ms, current_base
    global waiting_start_line, last_l2_ms, last_r2_ms, lap_count

    print("Dat xe o vi tri xuat phat...")

    # Đếm ngược 3 giây trên LED: 03 -> 02 -> 01
    t_start = time.ticks_ms()
    show_led_number(3, force=True)
    check_start_sensors()
    mark_start_origin()
    rem_ms = 1000 - time.ticks_diff(time.ticks_ms(), t_start)
    if rem_ms > 0:
        time.sleep_ms(rem_ms)

    for sec in (2, 1):
        show_led_number(sec, force=True)
        time.sleep(1)

    # Đặt bộ đếm số vòng về 00 và xuất phát
    lap_count = 0
    show_led_number(0, force=True)
    gc.collect()
    print("XUAT PHAT! (Bo dem = 00)")

    now_ms = time.ticks_ms()
    _launch_ms = now_ms
    _soft_start_active = SOFT_START_MS > 0
    current_base = float(straight_speed)

    waiting_start_line = True
    last_l2_ms = -10000
    last_r2_ms = -10000

    last_lap_ms = now_ms
    last_pid_us = time.ticks_us()
    last_imu_us = last_pid_us
    next_us = last_pid_us

    try:
        while True:
            if not pid_step():
                break
            next_us = time.ticks_add(next_us, LOOP_PERIOD_US)
            wait = time.ticks_diff(next_us, time.ticks_us())
            if wait > 0:
                time.sleep_us(wait)
            else:
                next_us = time.ticks_us()
    finally:
        _soft_start_active = False
        set_motor(0, 0)


main()
