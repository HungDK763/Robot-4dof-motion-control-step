# Motion_DK + Home_control Guide

> Kiến trúc mới: Homing dùng GPIO polling (không EXTI), Motion dùng timer ISR với trapezoidal profile

---

## 1. Home_control — GPIO Polling Homing

### Mục đích
Thay thế cách homing truyền thống (EXTI + async):
- Homing chạy **tuần tự** từng axis
- Dùng **GPIO polling** (đọc pin trực tiếp trong loop)
- Đảm bảo **không bỏ sót** endstop signal

### Luật homing
```
Mỗi DOF:
1. Set DIR = 1 (SET) → hướng về endstop
2. LOOP:
     - Phát xung STEP
     - delay 800µs (tốc độ homing ≈ 1250 steps/s)
     - đọc GPIO endstop
   UNTIL endstop pressed (GPIO = LOW)
3. Quay lùi N bước (HOME_BACKUP_DOFx)
4. Set pos_current = 0 → đây là home position
```

### Pin mapping
```
DOF 0 (Rail)    → EndStop4 (PA1)
DOF 1 (Rotation) → EndStop2 (PA0)
DOF 2 (Joint 2) → EndStop3 (PC14)
DOF 3 (Joint 3) → EndStop1 (PA8)
```

### API
```c
void Home_All(void);               // Homing tuần tự 4 axis
uint8_t Home_Axis(uint8_t dof, HomeState_t *state);  // Homing 1 axis
HomeState_t Home_GetState(void);   // Lấy trạng thái homing
```

### Thông số
```c
#define HOME_SPEED       200u      // steps/s
#define HOME_DWELL_US    800u      // delay giữa steps (µs)
#define HOME_MAX_STEPS   80000u    // timeout limit

#define HOME_BACKUP_DOF0 100u      // Quay lùi sau endstop
#define HOME_BACKUP_DOF1 50u
#define HOME_BACKUP_DOF2 50u
#define HOME_BACKUP_DOF3 50u
```

---

## 2. Motion_DK — Synchronized Multi-axis Motion

### Kiến trúc
```
Main Loop:
  ├─ (motion event) → Motion_Move4(s0,s1,s2,s3, v_min, v_max, accel)
  │                   └─ Set direction, velocity, steps_rem cho 4 axis
  │
  ├─ TIM5 @ 1kHz (ISR)
  │  └─ motion_execute() → Trapezoidal profile update
  │     • Tính decel_steps = v² / (2a)
  │     • Accel, constant speed, hoặc decel
  │     • Update prescaler (v → tốc độ pulse)
  │
  ├─ TIM4 @ 40kHz (ISR)
  │  └─ motion_step() → Generate STEP pulses
  │     • Prescaler counter → emit STEP
  │     • decrement steps_rem
  │
  └─ Main: Motion_UpdatePos() (once per move)
     └─ Update pos_current khi profile_done=1
```

### DOF0 Speed Scale (10x)
Động cơ 0 (Rail) có tỉ số truyền lớn (gear ratio), nên cần tốc độ pulse cao hơn.

```c
static const uint16_t s_speed_scale[4] = {10u, 1u, 1u, 1u};
```

Khi gọi `Motion_Move4(..., v_max, ...)`:
- DOF0: v_max_actual = v_max × 10
- DOF1-3: v_max_actual = v_max × 1

### Synchronized Motion
Tất cả 4 axis đến đích cùng lúc:

```c
Motion_Move4(s0, s1, s2, s3, v_min=200, v_max=1000, accel=5);

// Hệ thống tìm max steps:
max_steps = max(|s0|, |s1|, |s2|, |s3|)

// Tính speed ratio per axis:
s_ratio[i] = |steps[i]| / max_steps

// Áp dụng scale + ratio:
v_max_i = v_max × s_ratio[i] × scale[i]
accel_i = accel × s_ratio[i] × scale[i]
```

**Kết quả:** Axis ít steps → tốc độ thấp hơn → tất cả đến đích cùng 1 thời điểm

### API
```c
/* Cấp thấp — 1 axis */
void Axis_Move(uint8_t dof, int32_t steps, uint32_t speed);

/* Cấp cao — 4 axes sync với trapezoidal profile */
void Motion_Move4(int32_t s0, int32_t s1, int32_t s2, int32_t s3,
                  uint32_t v_min, uint32_t v_max, uint32_t accel);

/* Kiểm tra */
uint8_t Motion_IsDone(void);
void Motion_UpdatePos(void);

/* Control */
void Motion_EnableAll(void);
void Motion_DisableAll(void);

/* Callback (gọi từ HAL_TIM_PeriodElapsedCallback) */
void Motion_TIM_Callback(TIM_HandleTypeDef *htim);
```

### Ví dụ sử dụng
```c
// Debug motion — set thông số trong expressions window của IDE:
// g_dbg_steps[0] = 1000
// g_dbg_dir[0] = 0          (0 = ra xa, 1 = về nhà)
// g_dbg_vmin = 200
// g_dbg_vmax = 1000
// g_dbg_accel = 5
// g_dbg_trigger = 1         (kích hoạt move)

if (g_dbg_trigger) {
    g_dbg_trigger = 0u;

    int32_t steps[4];
    for (int i = 0; i < 4; i++) {
        steps[i] = (g_dbg_dir[i]) ? -g_dbg_steps[i] : g_dbg_steps[i];
    }

    Motion_Move4(steps[0], steps[1], steps[2], steps[3],
                 g_dbg_vmin, g_dbg_vmax, g_dbg_accel);
}
```

---

## 3. Initialization (main.c)

```c
/* Sau khi init peripheral */
Motion_EnableAll();

/* Homing */
CLCD_I2C_SetCursor(&LCD, 0, 0);
CLCD_I2C_WriteString(&LCD, "Homing...       ");

Home_All();  // ← Homing tuần tự GPIO polling

if (Home_GetState() == HOME_STATE_ERROR) {
    // Handle error
}

CLCD_I2C_SetCursor(&LCD, 0, 0);
CLCD_I2C_WriteString(&LCD, "Home OK!        ");
HAL_Delay(1000);
```

---

## 4. Velocity Profile — Trapezoidal

### Công thức
```
Khi motion_execute() gọi mỗi 1ms (TIM5):

decel_steps = v² / (2 × accel)  // số step cần thiết để giảm tốc

if (rem ≤ decel_steps):
    v -= accel                  // Giảm tốc
else if (v < v_max):
    v += accel                  // Tăng tốc
else:
    v unchanged                 // Tốc độ hằng số
```

### Ví dụ timing
```
v_min=200 steps/s, v_max=1000, accel=5 steps/s²

t=0ms:   v=200  (startup)
t=100ms: v=700  (accelerating: 200 + 5×100)
t=200ms: v=1000 (reached max)
t=...    v=1000 (constant speed)
t=decel_start: v begins decelerating
t=finish: v=200 (near target)
```

---

## 5. Pulse Engine (TIM4 @ 40kHz)

### Software Prescaler
```
prescaler = TIM4_FREQ / (v_steps_per_sec × 2)
          = 40000 / (v × 2)

// Mỗi pulse = 2 ticks TIM4 (HIGH + LOW):
prescaler_cnt++
if (prescaler_cnt ≥ prescaler):
    prescaler_cnt = 0
    toggle STEP pin
```

### DIR Setup Time
```
Sau khi set DIR pin → phải chờ ~50µs trước khi phát STEP
dir_delay = 2 ticks TIM4 @ 40kHz ≈ 50µs
```

---

## 6. Comparison: Old vs New

| Aspect | Motion.c (old) | Motion_DK + Home_control (new) |
|--------|---|---|
| Homing | EXTI ISR + async state machine | GPIO polling, sequential |
| Motion profile | TIM5 ISR | TIM5 ISR (same) |
| Pulse engine | TIM4 ISR | TIM4 ISR (same) |
| Speed scale | Baked into Motion_Start | Dynamic in Motion_Move4 |
| Position update | Edge-detected (once per move) | Edge-detected (once per move) |
| Synchronization | Built-in ratio calculation | Built-in ratio calculation |

---

## 7. Troubleshooting

### Motors don't move after homing
- ✓ Check: `axis[i].is_homed = 1` after Home_All()
- ✓ Check: `axis[i].pos_current = 0` (home position set)
- ✓ Check: Motion_Move4() called, prescaler set

### Homing timeout (HOME_STATE_ERROR)
- ✓ Check: Endstop GPIO wired + pullup
- ✓ Check: HOME_DWELL_US not too small (800µs is safe)
- ✓ Check: HOME_MAX_STEPS large enough

### One axis slower than others
- ✓ Check: Motion_Move4() called (synchronized ratio)
- ✓ Check: s_speed_scale[dof] correct (DOF0 = 10)

### Motors only move a few pulses
- ✓ Check: Motion_UpdatePos() only called once per move (edge detection)
- ✓ Check: profile_done flag reset correctly
