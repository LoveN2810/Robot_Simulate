# Robot_Simulate — Trạm robot Yaskawa MotoMINI

Mô phỏng 3D trạm robot **Yaskawa MotoMINI + YRC1000micro + MP3300** phục vụ
4 bài thí nghiệm:

| Bài | Nội dung |
|---|---|
| **Bài 1** | Dạy điểm, jog 6 trục, chạy job INFORM trên pendant |
| **Bài 2** | MC (MP3300) điều robot qua REMOTE/IN#1 — nhặt phôi băng tải, đặt bàn xoay; có chế độ **TỰ DẠY P0…P999 + MAIN tự do** |
| **Bài 3** | Gantry MP3300 3 trục — nhặt phôi tại ô −90° bàn xoay → bin |
| **Bài 4** | Ethernet ảo HSES/UDP 10040 + cửa sổ PC Client |

## Yêu cầu

- Windows, Python 3.10+
- PySide6, numpy, matplotlib, pandas, openpyxl… (xem `Robot_Simulate/requirements.txt`)

## Cài đặt & chạy

```powershell
cd Robot_Simulate
python -m venv env
env\Scripts\activate
pip install -r requirements.txt

python Robot_Simulate.py               # giao diện đầy đủ
python Robot_Simulate.py --selftest    # kiểm thử headless + chụp ảnh
python Robot_Simulate.py --selftest-gl # kiểm tra OpenGL thật
```

## Cấu trúc

```
.
├── README.md
├── Robot_Simulate.slnx        # solution Visual Studio
└── Robot_Simulate/
    ├── Robot_Simulate.py      # điểm khởi động
    ├── requirements.txt
    ├── TÀI_LIỆU_THỰC_HIỆN.md  # tài liệu chi tiết 4 bài + kiểm thử
    └── robot_sim/
        ├── app.py             # GUI, selftest
        ├── core/              # động học, robot, MC, I/O, HSES
        └── ui/                # panel, 3D OpenGL, PC Client
```

Tài liệu đầy đủ: [`Robot_Simulate/TÀI_LIỆU_THỰC_HIỆN.md`](Robot_Simulate/TÀI_LIỆU_THỰC_HIỆN.md)
