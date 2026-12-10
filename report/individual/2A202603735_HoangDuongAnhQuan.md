# Báo cáo Day 24 · Robot

- **Họ tên:** Hoàng Dương Anh Quân
- **MSSV:** `2A202603735`
- **Nhánh chính:** Robot (`src/robot/`)
- **Môi trường:** Python `3.11.9`, NumPy `2.4.6`, Pytest `9.2.0` (Windows CPU, chạy hoàn toàn offline)
- **Commit chạy thí nghiệm (`all`):** `4a4051f` · **Commit chẩn đoán trước `reveal`:** `e824880` (`docs: record diagnosis before reveal`)
- **Dấu vân tay lời giải (`solution_sha`):** `3b4a497c2e99` (giữ nguyên xuyên suốt `A`, `B`, `C`, `diagnose`, `reveal`)
- **Đường dẫn dữ liệu kết quả:**
  - Tổng hợp JSON: `src/robot/results.json`
  - Bảng thí nghiệm & nhật ký: `src/robot/results/A.csv`, `src/robot/results/B.csv`, `src/robot/results/C.csv`, `src/robot/results/runs.csv`
- **Tổng hợp verifier (`python verify.py --mssv 2A202603735 --rerun`):** **`54/54 mục PASS`** (mã thoát `0`, không có `FAIL`)
  - Toàn bộ kiểm tra cấu trúc, quy trình (`predict` trước thí nghiệm, `diagnose` và commit trước `reveal`), tái lập kết quả (`--rerun` cho A, B, C và `diagnose` với dung sai `1e-4`), và `pytest` (`56 passed, 1 skipped` cho test ngoài `TRACK4_SIM`; cả 7 TODO và 3 Bonus đều PASS) đều đạt **PASS**.
  - Ngưỡng tổng hợp trên tập `eval`: 7/9 ngưỡng đạt **PASS** (`ATE = 0,05948 m ≤ 0,093 m`; `NEES in-band = 0,37954 ≥ 0,211`; `NIS in-band = 0,93200 ≥ 0,743`; `FDE = 1,56904 m ≤ 2,248 m`; `HOTA = 0,33331 ≥ 0,204`; `IDF1 = 0,40777 ≥ 0,207`; `diagnosis_accuracy = 0,75000 ≥ 0,400`), và 2/9 ngưỡng ở trạng thái **WARN** (`detection_delay = 24,39760 s > 19,477 s`; `false_alarms_per_min = 5,58171 > 4,006 lần/phút`), được phân tích nguyên nhân chi tiết ở Mục C.

---

## A · Offset thời gian

### 1. Dự đoán trước thí nghiệm

- **Thời điểm ghi (`predict A`):** `2026-12-10T17:13:03.439612+07:00` (trước khi chạy TN A lúc `17:16:28.886276+07:00`), **SHA:** `5f58e458c206`.
- **Nội dung dự đoán:**
  > *"Khi offset thời gian LiDAR tăng từ 0 lên 200 ms trong phòng 10x10 m, chế độ nearest không bù sẽ làm ATE tăng và tỷ lệ NIS trong dải 95% giảm mạnh đặc biệt ở các đoạn robot quay do sai lệch v*dt và omega*dt*r; ngược lại chế độ compensated (nội suy pose kết hợp ước lượng tau theo cực tiểu hóa NIS trung bình) cùng gyro sẽ đạt ATE thấp nhất và ổn định nhất trên toàn dải offset."*
- **Cơ chế và điều kiện:** Robot vi sai di chuyển `v ≤ 0,5 m/s`, `|ω| ≤ 1,5 rad/s` trong phòng mô phỏng 2D `10 × 10 m` với 6 beacon cố định, odometry 50 Hz, gyro 100 Hz, LiDAR 10 Hz có offset quét `Δt ∈ {0,00; 0,05; 0,10; 0,15; 0,20} s` trên 4 seed tuning (gồm 1 lượt sạch và 3 lượt có lỗi `wheel_slip`, `gyro_drift`, `lidar_jump` ở `t = 25 s`) và 4 seed eval có lỗi ẩn.

### 2. Kết quả theo cấu hình, split và mức offset

Tiêu chí chọn trên `tuning`: cực tiểu hóa **ATE trung bình [m]** trên toàn bộ 20 lượt (`4 seed × 5 mức offset`). Cấu hình được chọn trên `tuning` là **`mode = compensated`, `use_gyro = False`** (`ATE trung bình = 0,02841 m`), sau đó cố định để chạy đánh giá trên `eval`.

**Bảng A1 · Tổng hợp theo cấu hình và split (trích từ `results/A.csv`, mỗi nhóm `n = 20` lượt chạy 60 s):**

| Split | Cấu hình (`mode`, `use_gyro`) | ATE TB [m] | ATE max [m] | NEES trong dải 95% | NIS trong dải 95% | NIS TB (2 dof) | Sai số ước lượng `|τ̂ - τ|` TB [s] |
|---|---|---:|---:|---:|---:|---:|---:|
| `tuning` | `compensated`, `False` *(được chọn)* | **0,02841** | **0,06064** | **0,7910** | **0,9470** | **2,0768** | 0,0040 |
| `tuning` | `compensated`, `True` | 0,03587 | 0,06242 | 0,6314 | 0,8589 | 4,1833 | 0,0040 |
| `tuning` | `nearest`, `False` | 0,06333 | 0,14763 | 0,3337 | 0,9353 | 2,3568 | 0,1000 |
| `tuning` | `interpolated`, `False` | 0,06409 | 0,14783 | 0,3297 | 0,9358 | 2,3525 | 0,1000 |
| `tuning` | `nearest`, `True` | 0,07188 | 0,15432 | 0,2351 | 0,8096 | 7,9122 | 0,1000 |
| `tuning` | `interpolated`, `True` | 0,07271 | 0,15451 | 0,2337 | 0,8100 | 7,9947 | 0,1000 |
| `eval` | `compensated`, `False` *(cấu hình chốt)* | **0,02611** | **0,05948** | **0,8115** (min `0,3795`) | **0,9437** (min `0,9320`) | **2,0819** | **0,0040** |

**Bảng A2 · Ảnh hưởng của offset `Δt` (`use_gyro = False`, trung bình trên 4 seed mỗi mức offset):**

| Offset `Δt` [s] | Tuning `nearest` ATE [m] | Tuning `nearest` NEES 95% | Tuning `interpolated` ATE [m] | Tuning `compensated` ATE [m] | Eval `compensated` ATE [m] | Eval `τ̂` TB [s] | Eval NEES 95% | Eval NIS 95% |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0,00 | 0,02751 | 0,7898 | 0,02814 | 0,02814 | 0,02581 | 0,0000 | 0,8148 | 0,9442 |
| 0,05 | 0,03888 | 0,6539 | 0,03986 | 0,02847 | 0,02619 | 0,0450 | 0,8107 | 0,9436 |
| 0,10 | 0,06084 | 0,1873 | 0,06105 | 0,02847 | 0,02619 | 0,0950 | 0,8107 | 0,9436 |
| 0,15 | 0,08196 | 0,0318 | 0,08389 | 0,02847 | 0,02619 | 0,1450 | 0,8107 | 0,9436 |
| 0,20 | 0,10746 | 0,0055 | 0,10751 | 0,02847 | 0,02619 | 0,1950 | 0,8107 | 0,9436 |

### 3. Phép tính minh họa từ `results/A.csv` và giải thích độ nhạy khi quay

Chọn mức **`Δt = 0,10 s`** từ hai hàng cụ thể trong `results/A.csv`:
- **Không bù (`nearest`, `use_gyro=False`):** `seed = 16864194972760170662` (tuning sạch), `offset = 0,10 s`, `estimated_offset = 0,00 s` cho **`ATE = 0,04963 m`**, `NEES trong dải = 0,1726`, `NIS TB = 2,2068`.
- **Có bù (`compensated`, `use_gyro=False`):** `seed = 2579734600907765277` (eval), `offset = 0,10 s`, `estimated_offset = 0,09 s` cho **`ATE = 0,01538 m`**, `NEES trong dải = 0,9587`, `NIS TB = 2,0013`.

**Phép tính minh họa tại `Δt = 0,10 s`** (nêu rõ giả định từ động học `drive_command` và hình học phòng `10 × 10 m`):
1. **Thành phần sai lệch tịnh tiến** (giả định robot chạy thẳng ở vận tốc danh định $v = 0,50\text{ m/s}$):
   $$e_{\text{trans}} = v \cdot \Delta t = 0,50 \times 0,10 = 0,050\text{ m}$$
   Giá trị `0,050 m` khớp rất sát với `ATE = 0,04963 m` trên seed sạch khi không bù, vì phần lớn thời gian vòng chạy robot đi thẳng giữa các waypoint.
2. **Thành phần sai lệch do quay** tại một beacon cách robot $r = 3,0\text{ m}$:
   - Với tốc độ quay trung bình $\omega = 0,40\text{ rad/s}$:
     $$e_{\text{rot}} = \omega \cdot \Delta t \cdot r = 0,40 \times 0,10 \times 3,0 = 0,120\text{ m}$$
     lớn gấp **2,4 lần** sai lệch tịnh tiến (`0,050 m`).
   - Tại khúc cua gắt (biên điều khiển $\omega = 1,50\text{ rad/s}$, $r = 3,0\text{ m}$):
     $$e_{\text{rot,max}} = 1,50 \times 0,10 \times 3,0 = 0,450\text{ m}$$
     lớn gấp **9 lần** sai lệch tịnh tiến và vượt xa độ lệch chuẩn đo cự ly LiDAR ($\sigma_r = 0,05\text{ m}$).

Do đòn bẩy góc nhân với khoảng cách beacon $r$, đoạn robot quay cực kỳ nhạy với sai lệch thời gian $\Delta t$; chính đoạn rẽ đầu tiên trước giây 18 giúp `estimate_time_offset` nhận dạng $\tau$ với sai số trung bình chỉ `0,0040 s` (trên lưới bước `0,01 s`). Khi không bù, ATE trung bình trên `tuning` tăng gần tuyến tính từ `0,02751 m` (`0,00 s`) lên `0,10746 m` (`0,20 s`) và `NEES 95%` sụp đổ từ `0,7898` xuống `0,0055` (bộ lọc quá tự tin nhưng lệch hệ thống). Trong khi đó, `nearest` và `interpolated` không bù gần như ngang nhau (`0,06333 m` vs `0,06409 m`) vì sai số lượng tử hóa 50 Hz ($\le 0,01\text{ s}$) nhỏ hơn nhiều so với offset `0,05–0,20 s`.

**Đối chiếu dự đoán A:** Phần dự đoán về `compensated` ổn định trên toàn dải offset và độ nhạy khi quay là **đúng**. Tuy nhiên, dự đoán `use_gyro=True` thắng đã **sai** trên tập tuning có lỗi: `use_gyro=True` có `ATE TB = 0,03587 m` và `NIS TB = 4,1833`, kém hơn `use_gyro=False` (`0,02841 m`, `NIS TB = 2,0768`). Cơ chế là vì 1/4 seed tuning bị lỗi `gyro_drift` (`+0,03 rad/s`), trong khi trạng thái EKF 3 chiều $[x, y, \theta]$ không ước lượng bias gyro còn phương sai gyro lại rất nhỏ ($\sigma_\omega = 0,015\text{ rad/s}$), khiến EKF đặt niềm tin quá lớn vào gyro bị trôi. Chọn `use_gyro=False` trên tuning hóa ra cũng bảo vệ rất tốt trên tập `eval` (nơi 3/4 seed có `gyro_drift`).

---

## B · Quỹ đạo và quyết định

### 1. Dự đoán trước thí nghiệm

- **Thời điểm ghi (`predict B`):** `2026-12-10T17:13:03.741150+07:00` (trước TN B lúc `17:20:59.123299+07:00`), **SHA:** `3a14d757e68c`.
- **Nội dung dự đoán:**
  > *"Với 4 kiểu người đi bộ ở horizon 1-3 s, CV sẽ đạt FDE và tỷ lệ miss thấp nhất ở người đi đều nhưng tăng sai số ở người quay đều (nơi CTRV bám cung tốt hơn) và đi-dừng/ngẫu nhiên; luật dừng dự đoán dùng biên 3-sigma dọc đường nối sẽ giảm mạnh số dừng thừa so với luật xấu nhất (v_h=1.6 m/s) ở cả C=0.1 m và C=1.2 m, nhưng có rủi ro dừng sót cao hơn khi người đổi hướng làm độ phủ nhóm cv_wrong giảm dưới mức lý thuyết 99.87%."*

### 2. Chọn `sigma_a` trên tuning và tổng hợp tracking

Tiêu chí chọn trên `tuning`: cực tiểu hóa **`fde` trung bình [m]** của mô hình CV trên 4 seed tuning.

**Bảng B1 · Chọn `sigma_a` trên `tuning` và kết quả `eval` (trích từ `results/B.csv`):**

| Split | `sigma_a` [m/s²] | FDE CV TB [m] | FDE CV max [m] | HOTA TB (min) | IDF1 TB (min) | MOTA TB |
|---|---:|---:|---:|---:|---:|---:|
| `tuning` | 0,5 | 1,8445 | 1,9382 | 0,1478 (0,1194) | 0,1211 (0,1040) | 0,4875 |
| `tuning` | 1,0 | 1,7157 | 1,7981 | 0,3561 (0,2745) | 0,3630 (0,2938) | 0,6821 |
| `tuning` | **2,0** *(được chọn)* | **1,6763** | **1,7547** | **0,4165** (0,3122) | **0,4723** (0,3713) | 0,7538 |
| `tuning` | 4,0 | 1,7156 | 1,7814 | 0,4168 (0,3138) | 0,4680 (0,3707) | 0,7614 |
| `eval` | **2,0** *(cấu hình chốt)* | **1,5128** | **1,5690** | **0,4123** (**0,3333**) | **0,5464** (**0,4078**) | **0,7853** |

`sigma_a = 0,5 m/s²` quá cứng khiến bộ lọc không theo kịp người quay/đổi hướng (`HOTA = 0,1478`), trong khi `4,0 m/s²` làm ước lượng vận tốc nhiễu hơn khiến FDE tăng nhẹ; `sigma_a = 2,0 m/s²` cân bằng tốt nhất giữa độ bám quỹ đạo và độ mượt vận tốc.

### 3. So sánh ba mô hình dự đoán theo kiểu người và horizon (tập `eval`, `sigma_a = 2,0 m/s²`)

**Bảng B2 · ADE [m], FDE [m] và tỷ lệ miss (`FDE > 0,5 m`) có trọng số theo số mẫu `n` trên 4 seed `eval`:**

| Kiểu người (`n`) | Horizon [s] | CV: ADE / FDE / Miss | CTRV: ADE / FDE / Miss | Static: ADE / FDE / Miss | Mô hình FDE tốt nhất |
|---|---:|---|---|---|---|
| `cv` (`n = 320`) | 1,0 | **0,2740 / 0,4274 / 0,2812** | 0,2864 / 0,4749 / 0,3500 | 0,6378 / 1,1282 / 1,0000 | **CV** |
| `cv` (`n = 320`) | 2,0 | **0,4827 / 0,9354 / 0,5969** | 0,5676 / 1,2005 / 0,7500 | 1,1802 / 2,1986 / 1,0000 | **CV** |
| `cv` (`n = 320`) | 3,0 | **0,7603 / 1,6612 / 0,8063** | 0,9556 / 2,1936 / 0,9313 | 1,7033 / 3,1876 / 1,0000 | **CV** |
| `ctrv` (`n = 436`) | 1,0 | 0,3290 / 0,5997 / 0,6766 | **0,2447 / 0,3568 / 0,2064** | 0,6584 / 1,1401 / 1,0000 | **CTRV** |
| `ctrv` (`n = 436`) | 2,0 | 0,7556 / 1,7464 / 1,0000 | **0,3827 / 0,6606 / 0,5550** | 1,1765 / 2,1232 / 1,0000 | **CTRV** |
| `ctrv` (`n = 436`) | 3,0 | 1,3736 / 3,3714 / 1,0000 | **0,5346 / 0,9842 / 0,7294** | 1,6399 / 2,8903 / 1,0000 | **CTRV** |
| `walk_stop` (`n = 339`) | 1,0 | **0,2650 / 0,4601 / 0,3658** | 0,2959 / 0,5384 / 0,4513 | 0,4401 / 0,7445 / 0,6549 | **CV** |
| `walk_stop` (`n = 339`) | 2,0 | **0,5359 / 1,1264 / 0,7758** | 0,6281 / 1,3377 / 0,8230 | 0,7682 / 1,3745 / 0,7581 | **CV** |
| `walk_stop` (`n = 339`) | 3,0 | 0,8871 / 1,9776 / 0,9528 | 1,0329 / 2,2510 / 0,9735 | **1,0778 / 1,9576 / 0,8761** | **Static** (FDE & Miss) |
| `random_walk` (`n = 400`) | 1,0 | 0,4147 / 0,7748 / 0,7425 | **0,3823 / 0,6976 / 0,5875** | 0,6456 / 1,0928 / 1,0000 | **CTRV** |
| `random_walk` (`n = 400`) | 2,0 | 0,8945 / 1,8933 / 0,9225 | **0,8048 / 1,6749 / 0,8525** | 1,1001 / 1,8908 / 1,0000 | **CTRV** |
| `random_walk` (`n = 400`) | 3,0 | 1,4496 / 3,1118 / 0,9775 | 1,2672 / 2,5956 / 0,9625 | **1,4680 / 2,4219 / 1,0000** | **Static** (FDE) |

**Phân tích và đối chiếu với bài đọc Schöller et al. (2020) (`docs/READING.md`):**
- Trên dữ liệu thật ngoài trời/hành lang rộng (ETH/UCY), Schöller et al. chỉ ra người đi bộ đa số đi thẳng tới đích với độ cong nhỏ trong vài giây, nên mô hình tuyến tính CV đơn giản cạnh tranh tốt với các mạng học sâu phức tạp.
- Ngược lại, trong phòng kín `10 × 10 m` của world Robot, chỉ 1/4 người là `cv` (và ngay cả `cv` cũng phải lái tránh tường trong vùng biên `1,2 m`, khiến `miss` ở 3 s lên tới `80,6%`). Ở `ctrv` (quay đều $\omega \in [0,55; 0,75]\text{ rad/s}$), ngoại suy tiếp tuyến của CV vọt ra ngoài vòng tròn làm `FDE(3 s) = 3,3714 m` — tệ hơn cả Static (`2,8903 m`) và gấp **3,4 lần** CTRV (`0,9842 m`). Ở `walk_stop` và `random_walk` tại horizon dài `3 s`, quỹ đạo dừng lại hoặc ngoặt ngược về gần vị trí cũ khiến Static có FDE thấp hơn CV. Điều này xác nhận rằng nhận định "CV đủ mạnh" của Schöller et al. **chỉ đúng khi điều kiện môi trường ít rẽ gắt và ít chế độ dừng/đổi hướng đột ngột**.

### 4. Luật dừng bảo vệ, mẫu thiếu track và độ phủ 3σ

Phép tính minh họa khoảng cách bảo vệ rút gọn $S_p = S_h + S_r + S_s + C + Z_d + Z_r$ (với $T_r = 0,15\text{ s}$, $T_s = 0,50\text{ s}$, $v_r = 0,5\text{ m/s}$, $a = 1,0\text{ m/s}^2$, $Z_d = 0,20\text{ m}$, $Z_r = 0,05\text{ m}$; chỉ dùng dạy học mô phỏng, không là chứng nhận an toàn):
- $C = 0,1\text{ m}, v_h = 1,6\text{ m/s}$: $S_p = 1,6(0,65) + 0,075 + 0,125 + 0,1 + 0,2 + 0,05 = 1,59\text{ m}$.
- $C = 1,2\text{ m}$ (vùng quét ngang ISO 13855 §9.3), $v_h = 1,6\text{ m/s}$: $S_p = 2,69\text{ m}$.
- $C = 1,2\text{ m}, v_h = 2,0\text{ m/s}$ (trường hợp đi nhanh theo Marvel & Norcross): $S_p = 2,95\text{ m}$.

**Cách xử lý mẫu thiếu track (`missing_track`):** Ở mọi thời điểm đánh giá, người chưa có track ghép hợp lệ (`track is None`, chiếm `297 / 1792 = 16,57%` tổng mẫu trên `eval`) vẫn được giữ nguyên trong mẫu số `n` và áp dụng **chính sách dừng bảo thủ** (`stop = True`). Do đó, thiếu track không gây thêm `missed_stops` nhưng đóng góp trực tiếp vào `extra_stops` khi người đó thực tế ở vùng an toàn.

**Bảng B3 · So sánh hai luật dừng × hai mức `C` trên tập `eval` (tổng hợp 4 seed, `n = 1792`, `danger = 49`, `missing_track = 297`):**

| Mức `C` [m] | Luật dừng | Dừng sót (`missed_stops`) | Tỷ lệ sót / nguy hiểm | Dừng thừa (`extra_stops`) | Thiếu track (`missing_track`) | Tổng mẫu `n` |
|---:|---|---:|---:|---:|---:|---:|
| 0,1 | `worst_case` ($S_p = 1,59\text{ m}$) | 13 | 26,53% (13/49) | 353 | 297 | 1792 |
| 0,1 | `predictive` (CV + $3\sigma$) | 15 | 30,61% (15/49) | 334 | 297 | 1792 |
| 1,2 | `worst_case` ($S_p = 2,69\text{ m}$) | **2** | **4,08%** (2/49) | 518 | 297 | 1792 |
| 1,2 | `predictive` (CV + $3\sigma$) | 3 | 6,12% (3/49) | **463** | 297 | 1792 |

**Bảng B4 · Độ phủ một phía $3\sigma$ thực nghiệm theo hướng tiếp cận ($\tau = 0,65\text{ s}$, tập `eval`) so với lý thuyết Gaussian $99,87\%$:**

| Nhóm | Số mẫu `n` | Độ phủ thực nghiệm $P(\text{err} \le 3\sigma)$ | Chênh lệch so với $99,87\%$ | Tỷ lệ vượt biên $3\sigma$ (lý thuyết: $0,13\%$) |
|---|---:|---:|---:|---:|
| `cv_right` (người đi đều `cv`) | 320 | **99,38%** (`0,99375`) | `-0,49` điểm % | 0,62% (gấp ~4,8 lần) |
| `cv_wrong` (`ctrv`, `walk_stop`, `random_walk`) | 1175 | **98,30%** (`0,98298`) | **`-1,57` điểm %** | **1,70%** (gấp **~13,1 lần**) |

**Phân tích rủi ro và đối chiếu dự đoán B:** Dự đoán B hoàn toàn **đúng**. Việc chuyển từ `worst_case` sang `predictive` ở $C = 1,2\text{ m}$ giúp giảm `55` lần dừng thừa (`518 → 463`, giảm `10,6%`), nhưng đánh đổi bằng việc tăng `missed_stops` từ `2 → 3` (`+50%` tương đối); ở $C = 0,1\text{ m}$ giảm `19` lần dừng thừa (`353 → 334`) nhưng đẩy số dừng sót lên `15/49` (`30,6%`). Nguyên nhân cốt lõi thể hiện ngay ở độ phủ $3\sigma$: ngay khi mô hình động học sai (`cv_wrong`), sai số hướng tiếp cận vượt biên $3\sigma$ gấp **13 lần** mức lý thuyết Gaussian vì hiệp phương sai $P$ của tracker CV không phản ánh được cú rẽ đột ngột hoặc tăng tốc từ trạng thái đứng yên. Trong robot cộng tác có người, chi phí của một lần dừng sót (va chạm) bất đối xứng rất lớn so với dừng thừa; do đó không thể chỉ dựa vào biên $3\sigma$ của một mô hình đơn mode CV để thu hẹp khoảng cách bảo vệ khi chưa có cơ chế bảo chứng đa mode hoặc dự phòng `worst_case`.

---

## C · Chẩn đoán

### 1. Dự đoán trước thí nghiệm và bằng chứng quy trình trước `reveal`

- **Thời điểm ghi (`predict C`):** `2026-12-10T17:13:04.020409+07:00` (trước TN C lúc `17:21:25.380800+07:00`), **SHA:** `0c12d3fcdcf0`.
- **Nội dung dự đoán:**
  > *"Trên các lượt chạy 60 s có lỗi xuất hiện giữa lượt, CUSUM tích lũy trên từng kênh residual chuẩn hóa (hiệu chỉnh tự tương quan) sẽ phát hiện wheel_slip (vốn ít làm tăng NIS beacon) và lidar_jump (xung nhảy timestamp) sớm hơn và chính xác hơn NIS cửa sổ, giảm số lượt bị cắt cụt (delay_censored) trong khi giữ tỷ lệ báo giả thấp; với gyro_drift dạng ramp chậm cả hai đều có độ trễ nhưng CUSUM định vị trực tiếp cảm biến lỗi."*
- **Bằng chứng thứ tự `diagnose` → `commit` → `reveal`:**
  - `diagnose` ghi lúc: `2026-12-10T17:21:45.846906+07:00` (`solution_sha = 3b4a497c2e99`)
  - **Commit trước `reveal`:** `e824880` (`docs: record diagnosis before reveal`, lưu `solution.py`, `results.json` chưa có `reveal`, và toàn bộ `results/*.csv`)
  - `reveal` chạy lúc: `2026-12-10T17:22:24.583488+07:00` (sau `diagnose` `38,7 s`, không sửa `solution.py`)

### 2. So sánh NIS cửa sổ (`window`) và `CUSUM` trên tập `tuning`

**Bảng C1 · So sánh `window` vs `cusum` trên cùng 4 seed `tuning` và cùng ngưỡng `h ∈ {4,0; 5,0}` (trích `results/C.csv`):**

| Seed tuning (Lỗi thật, `onset = 25,0 s`) | `h` | `window`: Chẩn đoán (`onset` [s]) | `window`: `delay` [s] / `censored` / `FA/phút` / `loss` | `cusum`: Chẩn đoán (`onset` [s]) | `cusum`: `delay` [s] / `censored` / `FA/phút` / `loss` |
|---|---:|---|---|---|---|
| `16864194972760170662` (`none`) | 4,0 | `none` (`—`) | 0,000 / `False` / 0,000 / 0,000 | `wheel_slip` (`49,81`) | 0,000 / `False` / 1,000 / 40,000 |
| `16864194972760170662` (`none`) | 5,0 | `none` (`—`) | 0,000 / `False` / 0,000 / 0,000 | **`none` (`—`)** | **0,000 / `False` / 0,000 / 0,000** |
| `17085224928028827073` (`wheel_slip`, 1,109×) | 4,0 | `none` (`—`) | **35,000 / `True`** / 0,000 / 65,000 | **`wheel_slip` (`31,30`)** | **6,300 / `False` / 0,000 / 6,300** |
| `17085224928028827073` (`wheel_slip`, 1,109×) | 5,0 | `none` (`—`) | **35,000 / `True`** / 0,000 / 65,000 | **`wheel_slip` (`31,30`)** | **6,300 / `False` / 0,000 / 6,300** |
| `11949354606471154762` (`gyro_drift`) | 4,0 | `gyro_drift` (`36,10`) | 11,104 / `False` / 0,000 / 11,104 | `wheel_slip` (`32,90`) | 13,904 / `False` / 0,000 / 43,904 |
| `11949354606471154762` (`gyro_drift`) | 5,0 | `gyro_drift` (`36,80`) | 11,804 / `False` / 0,000 / 11,804 | **`gyro_drift` (`39,70`)** | **14,704 / `False` / 0,000 / 14,704** |
| `18194599111570415442` (`lidar_jump`, +0,15 s) | 4,0 | `lidar_jump` (`27,76`) | 2,759 / `False` / 0,000 / 2,759 | **`lidar_jump` (`25,16`)** | **0,159 / `False` / 0,000 / 0,159** |
| `18194599111570415442` (`lidar_jump`, +0,15 s) | 5,0 | `lidar_jump` (`27,76`) | 2,759 / `False` / 0,000 / 2,759 | **`lidar_jump` (`25,16`)** | **0,159 / `False` / 0,000 / 0,159** |

- **Tổng hợp trên `tuning`:**
  - `window` (`h = 4,0` / `5,0`): loss TB = `19,716` / `19,891`; đúng 3/4 seed; có **1/3 lượt lỗi bị cắt cụt (`delay_censored = True`)** ở `wheel_slip` vì trượt bánh 10,9% chỉ làm NIS beacon tăng nhẹ từ ~`2,0` lên `2,16`, không bao giờ vượt ngưỡng `4,0`.
  - `cusum` (`h = 4,0`): loss TB = `22,591` (2/4 đúng, bị báo giả ở `h = 4,0`).
  - **`cusum` (`h = 5,0`, được chọn trên `tuning`):** loss TB = **`5,291`**, đúng **4/4 (100%)**, **`0` báo giả**, **`0` lượt `delay_censored`**. Phát hiện `wheel_slip` sau `6,300 s` (thay vì bỏ sót) và `lidar_jump` sau `0,159 s` (nhanh gấp 17 lần `window` vì bắt trực tiếp xung `time_residual`, không cần chờ robot tới khúc cua để NIS vọt lên). Với `gyro_drift`, `window` (`11,804 s`) sớm hơn `cusum` (`14,704 s`) khoảng `2,9 s` do bộ tích lũy `cusum` trên kênh `gyro_residual` đã chia theo hệ số tự tương quan dài hạn AR(1) để chống báo giả trên dây cung trượt 1 s.

### 3. Kết quả trên tập `eval` (cấu hình chốt `cusum, h = 5,0`, đối chiếu sau `reveal`)

**Bảng C2 · Đối chiếu chẩn đoán đã commit trước `reveal` với ground truth trên 4 seed `eval`:**

| Seed `eval` | Lỗi thật (`reveal`) | `onset` thật [s] | Chẩn đoán (`diagnose`) | `onset` báo [s] | `delay` [s] | `delay_censored` | `FA/phút` | Đúng (`correct`) | `loss` |
|---|---|---:|---|---:|---:|---|---:|---|---:|
| `2579734600907765277` | `gyro_drift` | 32,248 | `gyro_drift` | 14,407 | 9,559 | `False` | **5,582** | `False` *(báo sớm trước onset)* | 69,559 |
| `8902601329482014273` | `gyro_drift` | 21,886 | `gyro_drift` | 39,309 | 17,423 | `False` | 0,000 | **`True`** | 17,423 |
| `7890890072893816577` | `lidar_jump` | 23,386 | `lidar_jump` | 23,556 | **0,170** | `False` | 0,000 | **`True`** | 0,170 |
| `29556260724735598` | `gyro_drift` | 27,800 | `gyro_drift` | 52,198 | **24,398** | `False` | 0,000 | **`True`** | 24,398 |

- **Tổng hợp `eval`:** Độ đúng chẩn đoán = **`0,750`** (`3/4`, PASS ngưỡng `≥ 0,400`); phát hiện được **4/4 lỗi** (`0` lượt `delay_censored`, trung bình `delay = 12,887 s`); 3/4 seed có `0,000` báo giả/phút.
- **Giải thích 2 cảnh báo `WARN` của verifier và đối chiếu dự đoán C:**
  1. **`false_alarms_per_min = 5,582` (`WARN > 4,006`) ở seed `2579734600907765277`:** Cả 3 báo giả đều xảy ra trước `onset = 32,248 s`, bắt đầu ngay tại `t = 14,407 s` — đúng khúc cua đầu tiên của robot. Vì mức nền `median/MAD` ước lượng trong 10 s đầu diễn ra hoàn toàn trên đoạn đi thẳng (`ω ≈ 0`), phương sai góc odometry `kt²|Δθ| + kst²|Δs|` nhỏ hơn nhiều so với lúc quay gắt (`|ω| = 1,5 rad/s`), khiến `MAD` đánh giá thấp nhiễu kênh `gyro_residual` ở các khúc cua.
  2. **`detection_delay = 24,398 s` (`WARN > 19,477 s`) ở seed `29556260724735598`:** Do `gyro_drift` tăng tuyến tính chậm trong 20 s (`0 → 0,03 rad/s`) kết hợp hệ số tự tương quan dài hạn $(1+\rho)/(1-\rho)$ ước lượng trên nền đạt mức cao, tốc độ tích lũy CUSUM bị giảm để đổi lấy `0` báo giả.
  - **Đối chiếu dự đoán C:** Dự đoán đúng về ưu thế vượt trội của CUSUM với `wheel_slip` (0 bị cắt cụt so với `window` bỏ sót hoàn toàn) và `lidar_jump` (`0,16–0,17 s`), đồng thời thực nghiệm cũng chỉ rõ điểm yếu đã chưa lường hết trong dự đoán: phương sai nhiễu không dừng (non-stationary) giữa đoạn đi thẳng và đoạn quay làm đánh đổi độ nhạy/báo giả trên `gyro_residual` trở nên khắt khe khi chuẩn hóa bằng 10 s nền cố định.

---

## Giới hạn, tái lập và bằng chứng Bonus

### 1. Giới hạn của mô phỏng và điều kiện áp dụng
- **Mô hình cảm biến và chuyển động 2D:** Toàn bộ số liệu là kết quả mô phỏng NumPy 2D trong phòng trống `10 × 10 m` với 6 beacon đã biết vị trí tuyệt đối và không có vật cản tĩnh ngoài 4 người dạng đĩa bán kính `0,25 m`. Kết luận không suy thẳng sang robot thật trong môi trường có tường phức tạp, trượt bánh không đối xứng, nhiễu đa đường hay cảm biến không đồng bộ phần cứng.
- **Độ lớn và tốc độ lỗi:** Các lỗi được nén thời gian để quan sát trong 60 s; trên phần cứng thực tế, lỗi trôi gyro có thể chậm hơn nhiều (vài phút đến hàng giờ), đòi hỏi mô hình ước lượng bias trực tiếp trong state vector EKF (mở rộng trạng thái $x = [x, y, \theta, b_g]^T$) thay vì chỉ phát hiện hậu kiểm.
- **Giới hạn của dự đoán đơn mode và hướng học sâu (`docs/READING.md`):** Ba bộ dự đoán CV, CTRV, Static đều chỉ đưa ra một quỹ đạo đơn mode và bỏ qua tương tác giữa người–người hoặc người–tường. Các kiến trúc học sâu hiện đại như **MTR** (truy vấn theo ý định), **QCNet** (ngữ cảnh lấy tác nhân làm tâm), hay **Wayformer** (hợp nhất đa ngữ cảnh bằng attention) biểu diễn phân bố đa mode kèm xác suất, giúp đánh giá đồng thời sai số quỹ đạo (`minADE/minFDE`, độ hiệu chuẩn xác suất) cùng chi phí quyết định an toàn (`missed_stops` vs `extra_stops`) thay vì ép dự đoán về trung bình ở giữa hai nhánh rẽ.

### 2. Bằng chứng phần Bonus (+9 điểm mã nguồn + trình bày)

Cả 3 hàm Bonus trong `src/robot/robot_lab/solution.py` đã được cài đặt đầy đủ và **PASS** toàn bộ kiểm thử trong `tests/test_todos.py`:
1. **`ci_heading` (`+3`):** Hợp nhất hai ước lượng hướng có tương quan chưa biết bằng Covariance Intersection vô hướng và nội suy cung ngắn qua `±π`. Kiểm chứng: với `θ_a = 179°`, `θ_b = -179°`, `var_a = var_b = 0,04` → cho `θ_CI = -180,00°` và `var_CI = 0,0400` (không giảm ảo xuống `0,02` như giả định độc lập); với `var_a = 0,01 < var_b = 0,09` → chọn trọng số `w = 1` cho nguồn chính xác hơn (`θ_CI = 10,00°`, `var_CI = 0,0100`).
2. **`retrodict` (`+3`):** Cập nhật số đo trễ tuyến tính $x_{\text{cur}} = F x_{\text{old}} + w$ trực tiếp lên trạng thái hiện tại qua hiệp phương sai chéo $F P_{\text{old}} H^T$ mà không cần lưu/phát lại lịch sử. Kiểm chứng so với replay chuẩn trên bài kiểm tuyến tính: sai khác tuyệt đối lớn nhất trên vector trạng thái là `0,00e+00` và trên hiệp phương sai là `5,55e-17` (độ chính xác máy).
3. **`cusum_delay` (`+3`):** Mô phỏng độ trễ phát hiện của CUSUM (10 Hz, 120 s, lỗi bắt đầu tại `10 s`, dùng chung nhiễu để so sánh công bằng) theo độ dốc trôi tuyến tính. Kết quả với `seed = 0`: tại các độ dốc `slopes = [0,01; 0,03; 0,10; 0,30]`, độ trễ giảm đơn điệu **`[34,3; 14,7; 7,0; 2,0] s`**, xác nhận trực tiếp quan hệ nghịch biến giữa cường độ trôi và thời gian phát hiện của CUSUM.

*(Lưu ý: không thực hiện phần dữ liệu thật `Data-VF-lab24` do không có gói dữ liệu kèm theo.)*

### 3. Lệnh tái lập và ghi nhận sử dụng AI

Các lệnh tái lập toàn bộ kiểm thử và xác minh từ thư mục `src/robot/`:

```powershell
.\.venv\Scripts\python.exe -m pytest -v tests
.\.venv\Scripts\python.exe -X utf8 verify.py --mssv 2A202603735 --rerun
```

- **Ghi nhận sử dụng AI:** Sử dụng trợ lý AI để hỗ trợ kiểm tra công thức Jacobian/Joseph/retrodiction, đối chiếu cấu trúc kiểm thử và rà soát trình bày báo cáo; toàn bộ lời giải trong `solution.py`, thứ tự chạy thí nghiệm `predict → all → commit → reveal` và số liệu trích xuất đều đã được chạy lại và kiểm chứng độc lập bằng `pytest` và `verify.py --rerun`.
