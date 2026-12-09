# Giải thích 3 tần số trên TIM1 (24 kHz, 16 kHz, 8 kHz)

Dựa trên cấu hình `TIM1` cho M0 trong [main.h](../Inc/main.h) và [tim.c](../Src/tim.c):
- `TIM_1_8_CLOCK_HZ = 168000000` (168 MHz, `Prescaler = 0`)
- `CounterMode = TIM_COUNTERMODE_CENTERALIGNED3` (đếm tam giác lên/xuống)
- `TIM_1_8_PERIOD_CLOCKS = 3500` (`ARR = 3500`)
- `TIM_1_8_RCR = 2` (Repetition Counter)
- `MasterOutputTrigger = TIM_TRGO_UPDATE` (kích `ADC1/ADC2/ADC3`)
- `OCMode = TIM_OCMODE_PWM2`, `OCPolarity = HIGH`, `OCNPolarity = HIGH`

---

## Tóm tắt 3 tần số

| Tần số | Tên | Công thức | Ý nghĩa |
| --- | --- | --- | --- |
| **24 kHz** | Tần số PWM (`f_PWM`) | $\frac{168\text{ MHz}}{2 \times 3500}$ | Tốc độ đóng/ngắt MOSFET (cố định theo `ARR`). |
| **16 kHz** | Tần số trigger (`f_TRGO`) | $\frac{2 \times 24\text{ kHz}}{RCR + 1} = \frac{48\text{ kHz}}{3}$ | Tốc độ `TIM1` phát xung `TRGO` kích ADC chuyển đổi. |
| **8 kHz** | Tần số lấy mẫu FOC (`f_sample`) | $\frac{16\text{ kHz}}{2}$ ($T_s = 125\ \mu\text{s}$) | Tốc độ đọc dòng pha hợp lệ (chỉ lấy ở đáy `CNT = 0`) và chạy vòng PI. |

---

## Chi tiết từng tần số

1. **24 kHz (Tần số sóng mang PWM):**
   Trong chế độ `Center-Aligned`, `TIM1` đếm lên `0 → 3500` rồi đếm xuống `3500 → 0`. Một chu kỳ PWM đầy đủ mất `2 × 3500 = 7000` ticks → $f_{\text{PWM}} = 24\text{ kHz}$. Con số này không phụ thuộc vào `RCR`.

2. **16 kHz (Tần số `TRGO` kích ADC):**
   Mỗi chu kỳ PWM có **2 đầu mút** (1 Đáy `CNT = 0` và 1 Đỉnh `CNT = 3500`), tương ứng tần số chạm đầu mút `2 × 24 kHz = 48 kHz`. Với `RCR = 2`, cứ sau `RCR + 1 = 3` lần chạm đầu mút thì `TIM1` mới phát một sự kiện Update (`TRGO`) → $f_{\text{TRGO}} = 48\text{ kHz} / 3 = 16\text{ kHz}$.

3. **8 kHz (Tần số đo dòng và chạy vòng dòng FOC):**
   - Trên ODrive v3.6, điện trở shunt nằm ở **nhánh dưới (low-side)** nối GND, nên dòng pha chỉ đi qua shunt khi **MOSFET dưới đang ON**.
   - Với `PWM2`, khi `CNT < CCR` thì kênh bù `CHxN` (FET dưới) ở mức ON. Do đó tại **Đáy (`CNT = 0`)**, cả 3 FET dưới đều ON → đọc dòng hợp lệ. Tại **Đỉnh (`CNT = 3500`)**, cả 3 FET trên ON (FET dưới OFF) → mẫu đọc không dùng được.
   - Vì bước đếm `RCR + 1 = 3` là số lẻ, `TRGO` rơi luân phiên vào Đáy và Đỉnh. Lọc lấy riêng pha Đáy (`(TIM1->CR1 & TIM_CR1_DIR) == 0`) cho ra tần số vòng dòng thực tế $f_{\text{sample}} = 8\text{ kHz}$ ($T_s = 125\ \mu\text{s}$).

---

## Timeline trên 3 chu kỳ PWM liên tiếp

```text
Chu kỳ PWM (24 kHz):  |---- Chu kỳ 1 ----|---- Chu kỳ 2 ----|---- Chu kỳ 3 ----|
CNT đếm tam giác:     0  ──>  3500  ──>  0  ──>  3500  ──>  0  ──>  3500  ──>  0
Đầu mút (48 kHz):    [1]      [2]       [3]      [4]       [5]      [6]       [1]
                      ^                  ^                  ^                  ^
TRGO (16 kHz):      Bắn!               Bắn!               Bắn!               Bắn!
                    (Đáy)              (Đỉnh)             (Đáy)              (Đỉnh)
                   -> ĐO              -> BỎ              -> ĐO              -> BỎ
```

*(Trong 3 chu kỳ PWM = 24 kHz, có 2 phát `TRGO` = 16 kHz, và 1 phát ở Đáy = 8 kHz.)*

---

## Lưu ý nếu muốn đơn giản hóa

Nếu không muốn phải lọc Đáy/Đỉnh trong callback ADC, có thể đổi `TIM_1_8_RCR` trong [main.h](../Inc/main.h) thành **số lẻ** (để `RCR + 1` là số chẵn, `TRGO` luôn rơi cùng một phía):
- `RCR = 1` → `TRGO` 24 kHz (`Ts ≈ 41.7 µs`)
- `RCR = 3` → `TRGO` 12 kHz (`Ts ≈ 83.3 µs`)
- `RCR = 5` → `TRGO` 8 kHz (`Ts = 125 µs`)
