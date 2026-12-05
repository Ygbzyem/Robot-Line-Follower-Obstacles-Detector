# Bộ mô phỏng

[English](README.md) | **Tiếng Việt**

Bộ mô phỏng firmware-in-the-loop: biên dịch nguyên vẹn sketch thi đấu (`src/competition/Robot_Competition`) trên máy tính và chạy nó trên các sa bàn mô phỏng. Các header giả lập thay cho Arduino core, I2C, NVS, Wi-Fi và thư viện cảm biến; mô hình phẳng của xe khép vòng qua thanh cảm biến line, encoder, con quay và VL53L0X.

Bộ mô phỏng không bắt buộc: build và nạp code cho xe không cần nó, và CI không chạy nó.

```
test/sim/
├── README.md / vn.md
├── sim.cpp                 # mô hình xe, cảm biến, sa bàn + main()
├── stubs/                  # Arduino.h, Wire.h, Preferences.h, WiFi.h, WebServer.h, header Adafruit
├── tracks/                 # file sa bàn: mỗi dòng một đoạn "x1 y1 x2 y2" (mm); *.tgt = điểm đích
├── tools/
│   └── line_deviation.py   # khoảng cách lớn nhất giữa thanh cảm biến và line trong một lượt
└── bench/
    └── run.sh              # bộ benchmark
```

## Yêu cầu

`g++` (C++17), `python3`, `awk` và shell POSIX: Linux, macOS, WSL hoặc Git Bash trên Windows.

## Biên dịch

Chạy ở thư mục gốc repo:

```sh
D=src/competition/Robot_Competition
cat $D/Robot_Competition.ino $D/[a-z]_*.ino > test/sim/fw_all.ino      # ghép các tab giống công cụ Arduino
g++ -O2 -std=gnu++17 -w -Itest/sim/stubs -DFWFILE='"fw_all.ino"' test/sim/sim.cpp -o test/sim/robot_sim
```

## Chạy một sa bàn

```sh
TRK=test/sim/tracks/c5r113.txt ENDX=852 TRACE=trace.txt test/sim/robot_sim
```

Dòng in ra cuối cùng là `@@ RESULT why=<lý do dừng> t=<s> X=<mm> Y=<mm> TH=<độ> contact=<n> simT=<s>`. File `trace.txt` ghi `thời gian x y hướng pha` mỗi 20 ms (vị trí trục bánh). Thêm `DUMP=1` để in nhật ký sự kiện của lượt chạy.

| Biến | Mặc định | Ý nghĩa |
|---|---:|---|
| `TRK` | – | File sa bàn (bắt buộc) |
| `ENDX`, `ENDY` | 2400, tắt | Dừng khi xe vượt qua toạ độ x hoặc y này (mm) |
| `TMAX` | 30 | Giới hạn thời gian (s) |
| `X0`, `Y0`, `TH0` | -300, 0, 0 | Vị trí xuất phát (mm) và hướng (độ) |
| `CMD` | – | Dòng thông số áp dụng sau `USER_CFG`, ví dụ `kp 14;vmax 90` |
| `VMAXS` | 1157 | Tốc độ bánh tối đa (mm/s) |
| `TAU` | 0.1 | Hằng số thời gian đáp ứng tốc độ bánh (s) |
| `DBAND` | 0 | Vùng chết của motor (% PWM) |
| `WSKEW` | 0 | Độ lệch giữa hai bánh (0.03 = 3 %) |
| `SENSP` | 115 | Khoảng cách từ thanh cảm biến tới trục bánh (mm) |
| `PITCH` | 12 | Khoảng cách giữa các mắt cảm biến (mm) |
| `SRS` | 4.5 | Nửa bề rộng vùng mắt cảm biến nhìn thấy (mm) |
| `LHW` | 10 | Nửa bề rộng line (mm): 10 = line thi đấu 20 mm, 8 = line 16 mm |
| `SDLY` | 0.008 | Độ trễ cảm biến (s) |
| `OBX`, `OBY`, `OBL`, `OBW` | tắt | Viên gạch: x của mặt gần, y của tâm, chiều dài theo x, chiều rộng theo y (mm) |
| `TRACE` | trace.txt | File ghi vết |

## Benchmark

```sh
sh test/sim/bench/run.sh            # tất cả các bài, khoảng 10 phút
sh test/sim/bench/run.sh line square
JOBS=8 CMD="kp 14" sh test/sim/bench/run.sh hexagon
```

Mỗi bài chạy một họ sa bàn dưới nhiều biến thể vật lý (đáp ứng bánh, trễ cảm biến, lệch bánh, tốc độ tối đa thấp hơn, khoảng cách xuất phát). Kết quả của bản phát hành v1.0.0:

| Bài | Điều kiện đạt | v1.0.0 |
|---|---|---:|
| `line` | Xung vuông, zigzag và line lượn sóng tới cuối | 45 / 45 |
| `square` | Cụm ô vuông, ba kích thước, năm độ lệch | 265 / 270 |
| `circle_pairs` | Cặp vòng tròn tiếp xúc | 54 / 54 |
| `hexagon` | Cụm lục giác (tổ ong) | 137 / 150 |
| `circle_exit` | Thoát khỏi vòng tròn đúng nhánh ra | 39 / 45 |
| `circles` | Cụm vòng tròn tiếp xúc, thanh cảm biến cách line không quá 15 mm | 96 / 96 |
| `crossing` | Vòng line tự giao cắt, đi đủ một vòng | 21 / 60 |
| `avoid` | Gạch đặt dọc / ngang trên line thẳng: thời gian né và số lần chạm | dọc: 11 / 12 không chạm; ngang: chạm 12 / 12 |

## Giới hạn

Mô hình không có trượt bánh, bề mặt sa bàn hay thay đổi ánh sáng. Mô hình cảm biến được hiệu chuẩn theo dữ liệu ghi mỗi 2 mm trên xe thật (C3.30); cụm vòng tròn tiếp xúc đạt 96 / 96 ở đây nhưng không ổn định trên sa bàn thật. Hãy coi benchmark là phép kiểm tra hồi quy, không phải bảo đảm cho hành vi trên sa bàn.
