# Robot Arm v0.81 — Phân tích triển khai điều khiển

> Tài liệu này phân tích toàn bộ pipeline điều khiển robot arm: từ tọa độ định nghĩa sẵn trong code → nội suy Cartesian → động học nghịch → xung step cho động cơ, và cách hệ thống công tắc hành trình hoạt động bằng GPIO polling. Mục đích: làm tham chiếu để port sang STM32.

---

## Mục lục

1. [Kiến trúc tổng quan](#1-kiến-trúc-tổng-quan)
2. [Tầng 1 — Tọa độ & Queue](#2-tầng-1--tọa-độ--queue)
3. [Tầng 2 — Nội suy Cartesian](#3-tầng-2--nội-suy-cartesian)
4. [Tầng 3 — Động học nghịch (IK)](#4-tầng-3--động-học-nghịch-ik)
5. [Tầng 4 — Tạo xung Step](#5-tầng-4--tạo-xung-step)
6. [Công tắc hành trình & Homing](#6-công-tắc-hành-trình--homing)
7. [Thông số cấu hình quan trọng](#7-thông-số-cấu-hình-quan-trọng)
8. [Hướng dẫn port sang STM32](#8-hướng-dẫn-port-sang-stm32)

---

## 1. Kiến trúc tổng quan

```
Mảng tọa độ định nghĩa sẵn trong code
     │  { {X,Y,Z,E,v}, {X,Y,Z,E,v}, ... }
     ▼
┌──────────────────┐
│   coord_queue    │  Circular buffer các điểm tọa độ
└──────┬───────────┘
       │
       ▼  (mỗi iteration của loop / TIM ISR)
┌──────────────────────────────────────────┐
│             MAIN LOOP                    │
│                                          │
│  1. interpolator.updateActualPosition()  │  ← Tính X(t),Y(t),Z(t),E(t)
│  2. geometry.set(X-E, Y, Z)             │  ← IK → góc joint (trừ rail)
│  3. stepper.stepToPositionRad(angle)     │  ← Đặt target step
│  4. stepper.update()     [TIM ISR / BLK] │  ← Phát xung
│  5. if finished → load next coord        │  ← Lấy điểm tiếp theo
└──────────────────────────────────────────┘
```

Robot có **3 DOF**:
- **Trục Z** (`stepperRotate`): Xoay đế trong mặt phẳng XY
- **Trục Y** (`stepperLower`): Lower arm (cánh tay dưới)
- **Trục X** (`stepperHigher`): Upper arm (cánh tay trên)

---

## 2. Tầng 1 — Tọa độ & Queue

### Định nghĩa tọa độ sẵn trong code

Thay vì parse G-code runtime, toàn bộ điểm tọa độ được khai báo tĩnh:

```c
typedef struct {
    float x, y, z;   // mm — tọa độ world frame
    float e;         // mm — vị trí rail (bậc 0)
    float v;         // mm/s — tốc độ di chuyển
} CoordPoint;

// Định nghĩa chuỗi chuyển động
const CoordPoint motion_seq[] = {
    { 0.0f,  174.0f, 120.0f, 0.0f,  80.0f },  // home position
    { 80.0f, 150.0f,  50.0f, 0.0f, 100.0f },  // điểm làm việc 1
    { 80.0f, 150.0f,  20.0f, 0.0f,  60.0f },  // hạ xuống
    { 0.0f,  174.0f, 120.0f, 0.0f,  80.0f },  // về home
};
#define SEQ_LEN (sizeof(motion_seq) / sizeof(CoordPoint))
```

### Queue

- Circular buffer các `CoordPoint`.
- Load tuần tự từ `motion_seq[]`, hoặc nhảy đến index bất kỳ nếu cần.
- Điểm tiếp theo chỉ được load khi `interpolator.isFinished() == true`.

---

## 3. Tầng 2 — Nội suy Cartesian

**File:** `interpolation.cpp`

### Thuật toán

**Nội suy tuyến tính Cartesian** (đường thẳng trong không gian 3D), kết hợp **speed profile** để điều chỉnh gia tốc.

#### Thiết lập chuyển động — `setInterpolation(P0, P1, v)`

```
ΔX = P1.x - P0.x
ΔY = P1.y - P0.y
ΔZ = P1.z - P0.z
ΔE = P1.e - P0.e

dist = √(ΔX² + ΔY² + ΔZ²)      ← khoảng cách Euclidean 3D
if dist < |ΔE|: dist = |ΔE|     ← đảm bảo E-axis được tính
if v < 5: v = √dist × 10        ← tự tính v nếu không đặt

tmul = v / dist                  ← hệ số thời gian (s⁻¹)
startTime = micros()
```

#### Cập nhật vị trí — `updateActualPosition()` (gọi mỗi loop)

```
t = (micros() - startTime) / 1_000_000   ← thời gian trôi qua (giây)
```

Tính `progress ∈ [0, 1]` theo speed profile:

| Profile | Công thức | Đặc điểm |
|---------|-----------|-----------|
| **0 — FLAT** | `progress = t × tmul` | Vận tốc hằng số, dùng cho joystick realtime |
| **1 — ARCTAN** | `progress = atan(π·t·tmul − π/2) × 0.5 + 0.5` | S-curve nhẹ, gia tốc/giảm tốc mềm |
| **2 — COSINE** | `progress = −cos(t·tmul·π) × 0.5 + 0.5` | Ease-in-out hoàn toàn, mượt nhất — **default** |

Sau đó tính vị trí tức thời:

```
X(t) = X₀ + progress × ΔX
Y(t) = Y₀ + progress × ΔY
Z(t) = Z₀ + progress × ΔZ
E(t) = E₀ + progress × ΔE
```

Kiểm tra workspace (`isAllowedPosition`):

```
r² = (hypot(X,Y) − EE_OFFSET)² + Z²

Điều kiện hợp lệ:
  R_MIN² ≤ r² ≤ R_MAX²
  Z_MIN  ≤ Z  ≤ Z_MAX
  0 ≤ E ≤ RAIL_LENGTH  (nếu có rail)
```

Nếu vị trí ngoài vùng cho phép → dừng ngay, `state = 1`, log lỗi.

---

## 4. Tầng 3 — Động học nghịch (IK)

**File:** `robotGeometry.cpp`

### Cấu trúc robot

```
Top view (XY):          Side view (RZ):
                              Z
    Y                         │  ● end-effector
    │  ● end-effector          │ /  high_shank (L2)
    │ /                        │/
    │/ ← rot                  ●── R
    ●──── X                   │ \  low_shank (L1)
   base                       │  \
                              ●  base
```

### Thuật toán tính góc

**Input:** `(X, Y, Z)` mm  
**Output:** `(rot, low, high)` radian

```
Bước 1: Bán kính XY
  rrot_ee = √(X² + Y²)
  rrot    = rrot_ee − ee_offset      ← trừ offset đầu cặp

Bước 2: Bán kính trong mặt phẳng RZ
  rside = √(rrot² + Z²)

Bước 3: Góc xoay đế (XY plane)
  rot = asin(X / rrot_ee)

Bước 4: Góc upper arm — Law of Cosines
  cos(γ) = (L1² + L2² − rside²) / (2·L1·L2)
  high   = π − γ                    ← góc nội tiếp

Bước 5: Góc lower arm — 2 trường hợp
  Nếu Z > 0:
    low = acos(Z/rside) − acos((L1²−L2²+rside²) / (2·L1·rside))
  Nếu Z ≤ 0:
    low = π − asin(rrot/rside) − acos((L1²−L2²+rside²) / (2·L1·rside))

Bước 6: Chuyển high thành góc tuyệt đối
  high = high + low
```

> **Lý do bước 6:** `high` ban đầu là góc tương đối giữa 2 cánh tay. Cộng `low` vào để được góc tuyệt đối so với gốc tọa độ, khớp với cách stepper đo vị trí.

### Thông số hình học (config.h)

```c
LOW_SHANK_LENGTH  = 120.0 mm    // L1 — cánh tay dưới
HIGH_SHANK_LENGTH = 120.0 mm    // L2 — cánh tay trên
END_EFFECTOR_OFFSET = 54.0 mm   // khoảng cách trục quay → gripper
```

---

## 5. Tầng 4 — Tạo xung Step

**File:** `RampsStepper.cpp`

### Chuyển đổi góc → step

```
radToStepFactor = (gearRatio × stepsPerRev) / (2π)

gearRatio    = MAIN_GEAR_TEETH / MOTOR_GEAR_TEETH = 90/20 = 4.5
stepsPerRev  = MICROSTEPS × STEPS_PER_REV = 16 × 200 = 3200

→ radToStepFactor = 4.5 × 3200 / (2π) ≈ 2292 steps/rad

targetStep = angle_rad × radToStepFactor
```

### Tạo xung — `update()` (**BLOCKING**)

```c
// Tiến tới
while (target > current) {
    digitalWrite(DIR, inverse);
    digitalWrite(STEP, HIGH);
    digitalWrite(STEP, LOW);   // 1 pulse = 1 step
    current++;
}
// Lùi về
while (target < current) {
    digitalWrite(DIR, !inverse);
    digitalWrite(STEP, HIGH);
    digitalWrite(STEP, LOW);
    current--;
}
```

> **Quan trọng:** `update()` là **blocking** — không trả về cho đến khi motor đến đích. Tốc độ pulse = tốc độ thực thi vòng lặp CPU. Không có acceleration riêng ở tầng này — velocity shaping đã được xử lý hoàn toàn bởi speed profile ở tầng interpolation.

### Sơ đồ timing tổng hợp

```
loop() iteration:
  ├── updateActualPosition()  → ~vài µs (float math)
  ├── geometry.set()          → ~vài µs (trig functions)
  ├── stepToPositionRad() ×4  → ~µs (chỉ gán biến)
  └── update() ×4             → BLOCKING (ms → vài trăm ms tùy delta)
                                 ↑ đây là bottleneck chính
```

---

## 6. Công tắc hành trình & Homing

**File:** `endstop.cpp`, `endstop.h`

### Khởi tạo

```c
Endstop endstopX(X_MIN_PIN, X_DIR_PIN, X_STEP_PIN, X_ENABLE_PIN,
                 X_MIN_INPUT,   // 0=NO, 1=NC
                 X_HOME_STEPS,  // số step lùi ra sau khi chạm
                 HOME_DWELL,    // µs delay giữa các step
                 false);        // swap_pin (hack cho board thiếu pin)
```

### Logic đọc trạng thái switch

```c
bState = !(digitalRead(min_pin) ^ switch_input);
```

| `switch_input` | Loại switch | `digitalRead` khi chạm | `bState` |
|:--------------:|:-----------:|:-----------------------:|:--------:|
| 0 | NO (Normally Open) | 1 (HIGH) | **true** |
| 1 | NC (Normally Closed) | 0 (LOW) | **true** |

→ XOR normalize cả NO và NC về cùng một logic: `true = đã chạm`.

### Quy trình `home()` — homing đầy đủ 1 trục

```
home(dir):
  1. [swap_pin] set pin → INPUT_PULLUP
  2. Enable stepper (EN = LOW)
  3. Set DIR theo chiều tiến về switch
  4. LOOP:
       STEP HIGH → LOW
       delay(HOME_DWELL µs)         ← tốc độ homing = 1/HOME_DWELL
       đọc switch
     UNTIL switch == true (chạm)
  5. homeOffset(đảo dir):
       Đổi DIR (lùi ra)
       pulse thêm X_HOME_STEPS bước ← đây là vị trí ZERO thực tế
  6. [swap_pin] set pin → OUTPUT (trả lại pin dùng chung)
```

### Quy trình `homeSequence_UNO()` — homing đồng thời 2 trục

Dùng khi các motor chung 1 EN pin (UNO/CNC Shield):

```c
// Hai trục tiến đồng thời, từng step một
while (!endstopY.state() || !endstopX.state()) {
    endstopY.oneStepToEndstop(!INVERSE_Y);  // step NẾU chưa chạm
    endstopX.oneStepToEndstop(!INVERSE_X);  // step NẾU chưa chạm
}
// Trục nào chạm trước → dừng tại chỗ, chờ trục kia
endstopY.homeOffset(!INVERSE_Y);
endstopX.homeOffset(!INVERSE_X);
```

### Flow homing đầy đủ (gọi khi khởi động)

```
homeSequence() — gọi 1 lần trong main() trước vòng lặp chính
    │
    ├── home_axis(UPPER_ARM):
    │     while (GPIO_Read(X_MIN_PIN) != ACTIVE):
    │       pulse STEP + delay(HOME_DWELL µs)     ← polling GPIO, không interrupt
    │     pulse lùi X_HOME_STEPS bước → ZERO upper arm
    │
    ├── home_axis(LOWER_ARM):
    │     while (GPIO_Read(Y_MIN_PIN) != ACTIVE):
    │       pulse STEP + delay(HOME_DWELL µs)
    │     pulse lùi Y_HOME_STEPS bước → ZERO lower arm
    │
    ├── home_axis(ROTATION):
    │     while (GPIO_Read(Z_MIN_PIN) != ACTIVE):
    │       pulse STEP + delay(HOME_DWELL µs)
    │     pulse lùi Z_HOME_STEPS bước → ZERO rotation
    │
    └── home_axis(RAIL):
          while (GPIO_Read(E_MIN_PIN) != ACTIVE):
            pulse STEP + delay(HOME_DWELL µs)
          pulse lùi E_HOME_STEPS bước → ZERO rail
    │
    ▼
load motion_seq[0] → interpolator.setInterpolation(home_position, v)
    → Robot di chuyển đến vị trí ban đầu
```

> **Lưu ý:** Endstop chỉ là **GPIO INPUT_PULLUP, polling thuần túy** — không dùng EXTI interrupt. Hoàn toàn đủ vì homing chạy chậm (800µs/step), không bỏ sót tín hiệu.

### Thông số homing (config.h)

```c
#define HOME_DWELL    800   // µs delay giữa 2 step → ~1250 step/s
#define X_HOME_STEPS  1020  // bước lùi sau khi chạm endstop trục X (upper arm)
#define Y_HOME_STEPS  1900  // bước lùi sau khi chạm endstop trục Y (lower arm)
#define Z_HOME_STEPS  3640  // bước lùi sau khi chạm endstop trục Z (rotation)
#define X_MIN_INPUT   0     // NO switch
```

---

## 7. Thông số cấu hình quan trọng

```c
// Cơ học
LOW_SHANK_LENGTH    = 120.0 mm
HIGH_SHANK_LENGTH   = 120.0 mm
END_EFFECTOR_OFFSET = 54.0  mm
MOTOR_GEAR_TEETH    = 20
MAIN_GEAR_TEETH     = 90    → gearRatio = 4.5

// Stepper
STEPS_PER_REV = 200          // full steps/vòng (NEMA17)
MICROSTEPS    = 16
→ radToStepFactor ≈ 2292 steps/rad

// Workspace
R_MIN ≈ 46 mm                // bán kính tối thiểu (tính từ SHANKS_MIN_ANGLE_COS)
R_MAX ≈ 225 mm               // bán kính tối đa   (tính từ SHANKS_MAX_ANGLE_COS)
Z_MIN = -140 mm
Z_MAX = 150 mm

// Homing
HOME_DWELL    = 800 µs
X_HOME_STEPS  = 1020
Y_HOME_STEPS  = 1900
Z_HOME_STEPS  = 3640
```

---

## 8. Hướng dẫn port sang STM32

### Vấn đề chính: `update()` là BLOCKING

Trên Arduino, vòng lặp `while` trong `update()` chạy ở tốc độ CPU (~16 MHz). Trên STM32 (~168 MHz) sẽ cực kỳ nhanh — cần **timer interrupt** để kiểm soát tốc độ pulse và giải phóng CPU.

### Kiến trúc khuyến nghị

```
STM32 Architecture:
  ┌─────────────────────────────────────────────────────┐
  │  USART_IRQ (bất đồng bộ)                            │
  │    → nhận ký tự → buffer → parse G-code → queue    │
  └─────────────────────────────────────────────────────┘
  ┌─────────────────────────────────────────────────────┐
  │  TIM_Period_IRQ @ 20kHz (50µs period)               │
  │    ├── interpolator.update(TIM_CNT)  → X(t),Y(t),Z(t)
  │    ├── ik.calculate(X,Y,Z)           → angles[3]   │
  │    ├── for each stepper:                            │
  │    │     delta = targetStep - currentStep           │
  │    │     if delta != 0:                             │
  │    │       set DIR pin                              │
  │    │       pulse STEP pin (HIGH→LOW)                │
  │    │       currentStep += sign(delta)               │
  │    └── if all_on_target && !queue.isEmpty():        │
  │          execute_next_command()                     │
  └─────────────────────────────────────────────────────┘
```

### Bảng so sánh thay thế

| Thành phần | Arduino (hiện tại) | STM32 (thay thế) |
|------------|-------------------|------------------|
| Step pulse | `digitalWrite HIGH/LOW` blocking | `HAL_GPIO_WritePin()` trong TIM ISR |
| Direction | `digitalWrite(DIR, ...)` | `HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, ...)` |
| Enable | `digitalWrite(EN, LOW)` | `HAL_GPIO_WritePin(EN_PORT, EN_PIN, GPIO_PIN_RESET)` |
| Timing homing | `delayMicroseconds(HOME_DWELL)` | `__DWT_Delay_us(HOME_DWELL)` hoặc TIM delay |
| Đọc endstop | `digitalRead(min_pin)` | `HAL_GPIO_ReadPin(MIN_PORT, MIN_PIN)` |
| Thời gian tuyệt đối | `micros()` | `DWT->CYCCNT / SystemCoreClock × 1e6` |
| Trig functions (IK) | `<math.h>` | `arm_math.h` (CMSIS-DSP) hoặc `<math.h>` |

### Logic giữ nguyên 100%

Các phần sau **không cần thay đổi gì** khi port:

- Toàn bộ công thức IK trong `robotGeometry.cpp`
- Toàn bộ công thức nội suy trong `interpolation.cpp`
- Logic XOR normalize endstop: `!(read ^ input)`
- Công thức chuyển đổi `radToStepFactor`
- Workspace validation `isAllowedPosition()`

### Tốc độ homing trên STM32

```c
// Thay vì delayMicroseconds(HOME_DWELL):
void step_with_delay(GPIO_TypeDef* step_port, uint16_t step_pin, uint32_t dwell_us) {
    HAL_GPIO_WritePin(step_port, step_pin, GPIO_PIN_SET);
    __DWT_Delay_us(dwell_us / 2);
    HAL_GPIO_WritePin(step_port, step_pin, GPIO_PIN_RESET);
    __DWT_Delay_us(dwell_us / 2);
}
```

### Kiểm soát tốc độ step

Tần số ISR = tốc độ tối đa của stepper. Ví dụ:
- ISR @ 20kHz → tối đa 20,000 step/s
- Với `radToStepFactor ≈ 2292`, tốc độ tối đa ≈ 8.7 rad/s ≈ 1.4 vòng/s

Điều chỉnh: giảm tần số ISR (chậm hơn, mượt hơn) hoặc skip N ISR period giữa 2 pulse.
