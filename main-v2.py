from machine import Pin, PWM, SoftI2C
import time
import struct

# ==========================================
# 1. KHỞI TẠO PHẦN CỨNG
# ==========================================
ena = PWM(Pin(14), freq=1000)
in1 = Pin(27, Pin.OUT)
in2 = Pin(26, Pin.OUT)
in3 = Pin(25, Pin.OUT)
in4 = Pin(33, Pin.OUT)
enb = PWM(Pin(32), freq=1000)

ena.duty_u16(0)
enb.duty_u16(0)

# Cảm biến MPU6050 (SCL=22, SDA=21)
i2c = SoftI2C(scl=Pin(22), sda=Pin(21), freq=400000)
addr = 0x68
mpu_ok = False
try:
    i2c.writeto_mem(addr, 0x6B, b'\x00')
    mpu_ok = True
except OSError:
    print("CANH BAO: Chua ket noi MPU6050 (SCL=22, SDA=21)")

# Cụm LED 7 thanh đôi (DATA=23, CLK=13, LATCH=5)
led_data = Pin(23, Pin.OUT)
led_clk = Pin(13, Pin.OUT)
led_latch = Pin(5, Pin.OUT)
SEG_CODE = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F]
_last_led_val = -1

# Cảm biến dò line 5 mắt TCRT5000L (từ Trái sang Phải: L2, L1, M, R1, R2)
sensor_pins = [19, 18, 17, 16, 4]
sensors = [Pin(p, Pin.IN) for p in sensor_pins]

# True = Dò VẠCH ĐEN (đèn trên mắt cảm biến TẮT khi gặp vạch đen)
line_detected = True

# ==========================================
# 2. THÔNG SỐ CUA GẮT (HARD TURN), GÓC 90° & PID
# ==========================================
TARGET_LAPS = 0              # 0 = Chạy đếm vòng liên tục; đặt 1, 2... để tự dừng khi đủ vòng
MIN_LAP_TIME_MS = 4000       # Khóa đếm trùng trong 4 giây sau khi qua vạch xuất phát

# Thông số Hard Turn chuyển từ C++ của bạn:
HARD_TRIGGER = 3             # Đếm 3 nhịp liên tiếp để chống nhiễu
HARD_SPEED = 200                                           # Tốc độ kéo bánh ngoài khi vào cua gắt / zích zắc (130 - 170)

# Dải tốc độ dò line PID:
straight_speed = 105
curve_speed = 88
sharp_curve_speed = 72
RECOVER_SPIN_SPEED = 135
ACCEL_STEP = 1.6

# Thông số góc vuông 90 độ:
BRAKE_90_MS = 22
CREEP_90_SPEED = 95
CREEP_90_MS = 36
TURN_FAST_SPEED = 145
TURN_SLOW_SPEED = 105
SPIN_BRAKE_MS = 20
TURN_90_TIMEOUT_MS = 950

Kp = 10000.0
Ki = 0.0
Kd = 7000.0

max_speed = 185
min_speed = -145
left_trim = 0
right_trim = 0

weights = [-5.5, -2.4, 0.0, 2.4, 5.5]
last_error = 0.0
last_turn_dir = 1
integral = 0.0
current_base = float(straight_speed)
corner_confirm_count = 0
hard_count_r = 0
hard_count_l = 0
loop_tick = 0

# Biến theo dõi điểm xuất phát và số vòng
lap_count = 0
last_lap_ms = 0
yaw_deg = 0.0
gyro_z_offset = 0.0
last_imu_ms = 0


# ==========================================
# 3. CÁC HÀM ĐIỀU KHIỂN & ĐỊNH VỊ
# ==========================================
def _shift_byte(byte_val):
    for i in range(7, -1, -1):
        led_clk.value(0)
        led_data.value((byte_val >> i) & 1)
        led_clk.value(1)


def show_led_number(num):
    global _last_led_val
    num = max(0, min(99, int(num)))
    if num == _last_led_val:
        return
    _last_led_val = num

    tens = SEG_CODE[num // 10]
    ones = SEG_CODE[num % 10]
    led_latch.value(0)
    _shift_byte(ones)
    _shift_byte(tens)
    led_latch.value(1)


def mark_start_origin():
    global yaw_deg, gyro_z_offset, last_imu_ms, lap_count
    yaw_deg = 0.0
    lap_count = 0

    if not mpu_ok:
        return

    total_gz = 0.0
    samples = 200
    for _ in range(samples):
        raw = i2c.readfrom_mem(addr, 0x47, 2)
        gz = struct.unpack(">h", raw)[0] / 131.0
        total_gz += gz
        time.sleep_ms(5)

    gyro_z_offset = total_gz / samples
    last_imu_ms = time.ticks_ms()


def update_yaw():
    global yaw_deg, last_imu_ms
    if not mpu_ok:
        return

    now = time.ticks_ms()
    dt = time.ticks_diff(now, last_imu_ms) / 1000.0
    last_imu_ms = now
    if 0 < dt < 0.5:
        raw = i2c.readfrom_mem(addr, 0x47, 2)
        gz = (struct.unpack(">h", raw)[0] / 131.0) - gyro_z_offset
        if abs(gz) > 0.6:
            yaw_deg += gz * dt


def is_aligned_with_start():
    if not mpu_ok:
        return True
    heading_diff = abs(((yaw_deg + 180.0) % 360.0) - 180.0)
    return heading_diff < 25.0


def constrain(value, min_value, max_value):
    return max(min_value, min(value, max_value))


def speed_to_duty(speed):
    return int(constrain(abs(speed), 0, 255) * 65535 / 255)


def set_motor(left_speed, right_speed):
    if 0 < left_speed < 50:
        left_speed = 55
    elif -55 < left_speed < 0:
        left_speed = -55
    if 0 < right_speed < 55:
        right_speed = 55
    elif -55 < right_speed < 0:
        right_speed = -55

    if left_speed > 0:
        in1.value(1)
        in2.value(0)
        ena.duty_u16(speed_to_duty(left_speed))
    elif left_speed < 0:
        in1.value(0)
        in2.value(1)
        ena.duty_u16(speed_to_duty(left_speed))
    else:
        in1.value(0)
        in2.value(0)
        ena.duty_u16(0)

    if right_speed > 0:
        in3.value(1)
        in4.value(0)
        enb.duty_u16(speed_to_duty(right_speed))
    elif right_speed < 0:
        in3.value(0)
        in4.value(1)
        enb.duty_u16(speed_to_duty(right_speed))
    else:
        in3.value(0)
        in4.value(0)
        enb.duty_u16(0)


def execute_90_turn(direction):
    """Rẽ góc 90 độ: Phanh -> Bò vào đỉnh góc -> Xoay 2 cấp -> Khóa tâm"""
    global last_error, last_turn_dir, integral, current_base, hard_count_r, hard_count_l

    last_turn_dir = direction
    hard_count_r = 0
    hard_count_l = 0

    set_motor(-85, -85)
    time.sleep_ms(BRAKE_90_MS)

    set_motor(CREEP_90_SPEED + left_trim, CREEP_90_SPEED + right_trim)
    time.sleep_ms(CREEP_90_MS)

    turn_start_yaw = yaw_deg
    if direction < 0:
        set_motor(-TURN_FAST_SPEED, TURN_FAST_SPEED)
        early_sensor = sensors[1]
        last_error = -2.4
    else:
        set_motor(TURN_FAST_SPEED, -TURN_FAST_SPEED)
        early_sensor = sensors[3]
        last_error = 2.4

    start_turn = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start_turn) < 120:
        update_yaw()
        time.sleep_ms(3)

    slowed_down = False
    while time.ticks_diff(time.ticks_ms(), start_turn) < TURN_90_TIMEOUT_MS:
        update_yaw()
        turned_angle = abs(yaw_deg - turn_start_yaw) if mpu_ok else 0.0

        if not slowed_down and (turned_angle >= 55.0 or early_sensor.value() == line_detected):
            slowed_down = True
            if direction < 0:
                set_motor(-TURN_SLOW_SPEED, TURN_SLOW_SPEED)
            else:
                set_motor(TURN_SLOW_SPEED, -TURN_SLOW_SPEED)

        if sensors[2].value() == line_detected:
            break
        time.sleep_ms(2)

    if direction < 0:
        set_motor(TURN_SLOW_SPEED, -TURN_SLOW_SPEED)
    else:
        set_motor(-TURN_SLOW_SPEED, TURN_SLOW_SPEED)
    time.sleep_ms(SPIN_BRAKE_MS)

    integral = 0.0
    current_base = float(sharp_curve_speed)


def pid_step():
    global last_error, last_turn_dir, integral, lap_count, last_lap_ms
    global corner_confirm_count, current_base, loop_tick, hard_count_r, hard_count_l

    loop_tick += 1
    if loop_tick >= 4:
        loop_tick = 0
        update_yaw()

    s = [1 if sensors[i].value() == line_detected else 0 for i in range(5)]
    L2, L1, M, R1, R2 = s[0], s[1], s[2], s[3], s[4]
    active_count = sum(s)

    # 1. VẠCH NGANG XUẤT PHÁT (+): Cả 5 mắt cùng bắt vạch & đúng hướng xuất phát
    if active_count == 5 and is_aligned_with_start():
        corner_confirm_count = 0
        hard_count_r = 0
        hard_count_l = 0
        now = time.ticks_ms()
        if time.ticks_diff(now, last_lap_ms) > MIN_LAP_TIME_MS:
            lap_count += 1
            last_lap_ms = now
            show_led_number(lap_count)
            print("HOAN THANH VONG:", lap_count)

            if TARGET_LAPS > 0 and lap_count >= TARGET_LAPS:
                set_motor(0, 0)
                print("DA DU SO VONG MUC TIEU - DUNG XE!")
                return False

        set_motor(curve_speed + left_trim, curve_speed + right_trim)
        return True

    # 2. GÓC VUÔNG RẼ TRÁI 90 ĐỘ (11100)
    if L2 == 1 and L1 == 1 and M == 1 and R1 == 0 and R2 == 0:
        corner_confirm_count += 1
        if corner_confirm_count >= 6:
            corner_confirm_count = 0
            execute_90_turn(-1)
            return True
    # 3. GÓC VUÔNG RẼ PHẢI 90 ĐỘ (00111)
    elif R2 == 1 and R1 == 1 and M == 1 and L1 == 0 and L2 == 0:
        corner_confirm_count += 1
        if corner_confirm_count >= 6:
            corner_confirm_count = 0
            execute_90_turn(1)
            return True
    else:
        corner_confirm_count = 0

    # 4. CUA GẮT (HARD TURN) CHUYỂN TỪ CODE C++ CỦA BẠN
    hard_right_now = (L2 == 0 and L1 == 0 and M == 0 and R1 == 0 and R2 == 1) or \
                     (L2 == 0 and L1 == 0 and M == 0 and R1 == 1 and R2 == 1)
    hard_left_now = (L2 == 1 and L1 == 0 and M == 0 and R1 == 0 and R2 == 0) or \
                    (L2 == 1 and L1 == 1 and M == 0 and R1 == 0 and R2 == 0)

    if hard_right_now:
        hard_count_r += 1
    else:
        hard_count_r = 0

    if hard_left_now:
        hard_count_l += 1
    else:
        hard_count_l = 0

    if hard_count_r >= HARD_TRIGGER:
        set_motor(HARD_SPEED, 0)
        last_error = 5.5
        last_turn_dir = 1
        current_base = float(sharp_curve_speed)
        time.sleep_ms(10)
        return True

    if hard_count_l >= HARD_TRIGGER:
        set_motor(0, HARD_SPEED)
        last_error = -5.5
        last_turn_dir = -1
        current_base = float(sharp_curve_speed)
        time.sleep_ms(10)
        return True

    # 5. VƯỢT QUA MŨI NHỌN ZÍCH ZẮC (00000) -> XOAY TẠI CHỖ TÌM NHÁNH TIẾP THEO
    if active_count == 0:
        set_motor(last_turn_dir * RECOVER_SPIN_SPEED, -last_turn_dir * RECOVER_SPIN_SPEED)
        current_base = float(sharp_curve_speed)
        return True

    # 6. XỬ LÝ ĐỈNH CHỮ V (cả L2 và R2 cùng chạm 2 nhánh)
    if L2 == 1 and R2 == 1:
        left_weight = L2 + L1
        right_weight = R1 + R2
        if right_weight > left_weight:
            last_turn_dir = 1
        elif left_weight > right_weight:
            last_turn_dir = -1
        else:
            last_turn_dir = -last_turn_dir
        error = last_turn_dir * 5.8
    else:
        sum_weight = sum(weights[i] for i in range(5) if s[i] == 1)
        error = sum_weight / active_count
        if error >= 1.2:
            last_turn_dir = 1
        elif error <= -1.2:
            last_turn_dir = -1

    abs_err = abs(error)
    if abs_err < 0.8:
        target_base = float(straight_speed)
    elif abs_err <= 2.5:
        target_base = float(curve_speed)
    else:
        target_base = float(sharp_curve_speed)

    if target_base < current_base:
        current_base = target_base
    else:
        current_base = min(target_base, current_base + ACCEL_STEP)

    integral = constrain(integral + error, -12.0, 12.0)
    D = error - last_error
    pid_value = Kp * error + Ki * integral + Kd * D
    last_error = error

    left_speed = constrain(current_base + left_trim + pid_value, min_speed, max_speed)
    right_speed = constrain(current_base + right_trim - pid_value, min_speed, max_speed)
    set_motor(left_speed, right_speed)
    return True


# ==========================================
# 4. ĐÁNH DẤU ĐIỂM XUẤT PHÁT & CHẠY ĐẾM VÒNG
# ==========================================
print("Giu xe dung yen tai vach ngang xuat phat...")
show_led_number(3)
mark_start_origin()

for sec in (2, 1):
    show_led_number(sec)
    time.sleep(1)

last_lap_ms = time.ticks_ms()
show_led_number(0)
print("XUAT PHAT! Da tich hop Hard Turn + Goc 90 do...")

set_motor(150 + left_trim, 150 + right_trim)
time.sleep_ms(60)

while True:
    if not pid_step():
        break
    time.sleep_ms(2)
