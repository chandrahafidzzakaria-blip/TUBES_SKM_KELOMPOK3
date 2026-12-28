# Sistem Kendali Tirai Otomatis Berbasis Sensor Cahaya Menggunakan PID

Repositori ini memuat *source code* firmware *bare-metal* (`main.c`) untuk Tugas Besar mata kuliah **Sistem Kendali dan Mekanika** (Kelompok 3, 26 November 2026) pada mikrokontroler **STM32F103C8 (Blue Pill)**.

## Anggota Kelompok 3
| No. | Nama | NIM |
| :--- | :--- | :--- |
| 1 | Chandra Hafidz Zakaria | 101032400031 |
| 2 | Aninditha Ivana | 101032400151 |
| 3 | Pramdhanirizqy Riswinanda Farros | 101032400019 |
| 4 | Andi Muhammad Abid Multazam | 101032400234 |

## Isi Repositori
- `main.c`: Firmware STM32F103C8 yang ditulis dengan akses register langsung (*standalone* tanpa HAL maupun CMSIS).
- `README.md`: Dokumentasi ringkas proyek.

## Gambaran Sistem
Sistem membuka dan menutup tirai secara otomatis berdasarkan intensitas cahaya yang diukur oleh sensor **BH1750**, menggunakan umpan balik posisi dari *encoder* sensor Hall satu kanal, serta digerakkan oleh **motor DC *gearbox* (JGA25)** melalui *driver* **L298N**.

- **Logika ambang cahaya (histeresis):**
  - **> 120 lux:** Tirai terbuka (`IN1 = HIGH`, `IN2 = LOW`).
  - **< 30 lux:** Tirai tertutup (`IN1 = LOW`, `IN2 = HIGH`, LED merah `PB10` menyala).
  - **30–120 lux:** Motor diam sehingga arah gerak tidak berosilasi akibat fluktuasi cahaya sesaat.
- **Pengaman berhenti otomatis (*auto-stop*):** Motor berhenti apabila jumlah pulsa mencapai **`pulseCount >= 1000`**, *limit switch* aktif, atau durasi gerak melampaui **`DURASI_LIMIT` (2,5 detik)**.

## Pemetaan Pin STM32F103C8
| Komponen | Pin STM32 | Keterangan |
| :--- | :--- | :--- |
| BH1750 | `PB8` (SCL), `PB9` (SDA) | *Hardware* `I2C1` *remap* (`AFIO_MAPR`), alamat `0x23` atau `0x5C` |
| Sensor Hall (1 kanal) | `PB5` | Input *pull-up* dan interupsi `EXTI9_5` (*rising edge*) |
| *Driver* Motor L298N | `PA0` (ENA), `PA1` (IN1), `PA2` (IN2) | `PA0` keluaran PWM `TIM2_CH1` (1 kHz pada *clock* 8 MHz HSI) |
| LED Indikator Tutup | `PB10` | Menyala saat tirai menutup |
| LED Status/Galat | `PC13` | Berkedip lambat saat normal, berkedip 3× cepat saat komunikasi I2C gagal |
| *Limit Switch* (opsional) | `PB0` (Tutup), `PB11` (Buka) | Input *pull-up* internal (*active-LOW*) |

> **Catatan:** Pada rangkaian fisik, *limit switch* (`PB0` dan `PB11`) serta LED hijau (`PB1`) tidak dipasang meskipun tetap dikonfigurasi dalam firmware.

## Konfigurasi Kendali PID
Nilai PWM dihitung setiap **100 ms** (`dt = 0.1f`) berdasarkan selisih antara target pulsa dan pulsa aktual dari sensor Hall:

```c
float Kp = 2.0f;
float Ki = 0.05f;
float Kd = 0.8f;
const uint32_t TARGET_PULSA = 1000;
