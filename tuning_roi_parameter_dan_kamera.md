# Tuning ROI, Parameter Penghitungan, dan Konfigurasi Kamera

Konteks: ESP32-S3 camera, frame QVGA 320x240, sudah terpasang menyatu dengan alat. Uji memakai 3 switch mouse sebagai sampel pil. Setelan UI saat analisis: `fg` tidak dicentang, `delta 10`, `as 0`, `min 30`, `max 6000`, `bg 31`, `open 1`, `frames 3`. Hasil `/count` = **62**, padahal hanya ada 3 objek.

Catatan metode: analisis memakai screenshot stream JPEG, bukan frame mentah, sehingga angka bersifat perkiraan. Pada ROI lama, simulasi hanya menghasilkan 24 (bukan 62), jadi frame mentah memiliki lebih banyak blob palsu.

---

## Bagian 1. ROI dan parameter penghitungan

### Kenapa hasilnya 62

Pada gambar hanya terlihat 3 objek, tetapi ROI lama ikut menangkap:

- palang di kiri (sekitar x 23–48, y 82–147),
- goresan di tepi kiri,
- pita gelap di tepi kanan (x ≥ ~292).

Penyebab utama yang diduga (belum terbukti di perangkat): `as = 0` (otomatis). Luas acuan 1 pil diambil dari median semua blob, termasuk blob noise yang kecil. Blob palang dan blob tepi yang besar lalu dibagi acuan kecil itu dan dihitung sebagai puluhan pil.

### ROI baru

| Konstanta | Lama | Baru |
|---|---|---|
| `ROI_X` | 16 | **54** |
| `ROI_Y` | 16 | 16 |
| `ROI_W` | 288 | **236** |
| `ROI_H` | 208 | **216** |

- Batas kiri 54 melewati ujung kanan palang (≈48) dengan margin sekitar 6 px.
- Batas kanan 290 membuang pita gelap di tepi kanan.
- Tinggi ditambah karena pil bawah (y ≈ 199–231) terpotong oleh batas bawah lama.

Jika overlay hijau di HTML memakai persentase tetap, ubah juga `.roi` (frame 320x240):

```css
.roi { left: 16.875%; top: 6.6667%; width: 73.75%; height: 90%; }
```

Hasil simulasi: dengan ROI baru saja (parameter lama tidak diubah), didapat 3 blob, sesuai 3 objek yang terlihat.

Konsekuensi: pil di area x < 54 tidak akan terhitung. Tray perlu diletakkan atau dibatasi secara fisik agar semua pil berada di dalam ROI. Alternatif jika area kiri ingin tetap dipakai: tambahkan satu persegi pengecualian khusus palang (perlu perubahan kode).

### Rekomendasi parameter

| Parameter | Sekarang | Saran | Alasan |
|---|---|---|---|
| `fg` | tidak dicentang | tetap | pil lebih gelap dari tray |
| `as` | 0 (auto) | **≈ 330** | luas 1 pil di frame ini 303–355 px (simulasi); mode auto rawan inflasi |
| `min` | 30 | **≈ 100** | pil asli ≥ 300 px, sedangkan 30 cocok untuk butir beras |
| `max` | 6000 | **≈ 2500** | sekitar 7x satu pil; di atas itu bukan pil (tangan atau tepi tray) |
| `delta` | 10 | 10–14 | kontras pil cukup kuat; naikkan sedikit untuk margin dari noise tepi |
| `bg` | 31 | 31 | di frame ini jendela lebih besar (61, 91) malah menambah blob palsu |
| `open` | 1 | 1 | cukup |
| `frames` | 3 | 3 (5 bila masih goyang) | median |

Kalibrasi `as`:

1. Luas satu pil bergantung pada `bg` dan `delta`. Finalkan keduanya dulu.
2. Letakkan **satu pil** di tray.
3. Setel `as` ke luas blob pil itu sampai `/count` menunjukkan 1.

Parameter di atas untuk pil di gambar (sekitar 25–30 px per sisi). Untuk beras, pakai `as ≈ 60–65` dan `min ≈ 30` seperti sebelumnya. Sebaiknya disimpan sebagai preset terpisah.

Catatan fisik: pil tengah-kiri punya pantulan putih di sisi kirinya, sehingga hanya bagian abu-abunya yang tersegmentasi. Mengurangi pantulan (cahaya lebih difus atau sudut lebih miring) akan membuat siluetnya lebih utuh.

---

## Bagian 2. Konfigurasi kamera sebelum `LOCK_CAMERA`

### Kesimpulan

Dari screenshot, **exposure sudah bagus dan tidak perlu diubah**. Yang perlu diperhatikan sebelum lock adalah cara mengunci dan gradasi cahaya.

### Hasil pemeriksaan gambar (ROI baru)

| Aspek | Hasil | Penilaian |
|---|---|---|
| Kecerahan | rata-rata 156, median 162, persentil 99 = 187 | baik, ada ruang di atas dan bawah |
| Clipping | gelap 0,01%, terang 0,05% | aman |
| Kontras pil | pil 1 dan 3 sekitar 90 tingkat lebih gelap dari latar, pil 2 sekitar 48 | pil 1 dan 3 jelas, pil 2 lebih lemah |
| Gradasi kiri ke kanan | ±176 di kiri-tengah turun ke ±123 di sisi kanan ROI (sekitar −30%) | masih bisa ditangani algoritma |
| Warna | R 144, G 162, B 154 | sedikit kehijauan, tidak berpengaruh karena penghitungan memakai grayscale |
| Gradasi atas ke bawah | 149–160, sedikit turun di bawah | rata |

Pil 2 (pantulan putih) mengalami saturasi lokal (nilai maksimum 254) hanya pada pantulannya. Itu masalah pencahayaan, bukan exposure keseluruhan.

### Yang perlu diperhatikan sebelum lock

1. **Jangan mengunci dengan angka tebakan.** Blok `LOCK_CAMERA` di `main_v3.cpp` memakai `aec_value = 300` dan `agc_gain = 5` hanya sebagai titik awal. Tujuannya mereproduksi kondisi yang sekarang bagus: latar sekitar 150–170, persentil 99 di bawah ~235, kontras pil tetap ≥ 50.
2. **Membaca nilai auto lalu mengunci tidak praktis.** Di library esp32-camera, `s->status` hanya mencerminkan nilai yang diset lewat API, bukan hasil konvergensi auto. Membaca register langsung bergantung pada tipe sensor (OV2640 dan OV5640 berbeda), dan tipe sensor belum diketahui. Cara praktisnya: setel manual sambil melihat statistik gambar.
3. **Kunci semuanya bersama-sama:** `set_exposure_ctrl(0)`, `set_aec2(0)`, `set_gain_ctrl(0)`, `set_whitebal(0)`, `set_awb_gain(0)`. Hanya mengunci exposure tidak cukup, karena gain dan white balance auto tetap menggeser kontras antar-frame.
4. **Biarkan lens correction menyala** (`set_lenc(1)`) agar gradasi di tepi berkurang. Pita gelap tajam di tepi kanan (kecerahan 38 setelah x ≈ 300) tampaknya bayangan dinding casing, bukan vignette lensa, dan sudah di luar ROI baru.
5. **Waspadai banding.** Jika lampunya LED dengan dimmer PWM atau lampu berdaya AC, exposure tetap bisa menimbulkan pita terang-gelap. Jika muncul, geser nilai `aec_value` sedikit.
6. **Fokus** belum bisa dinilai dari JPEG stream. Cek tepi pil lewat tombol "Ambil Foto (JPG)".

### Cara memverifikasi setelah lock

1. Ambil 10 frame berturut-turut untuk 3 pil yang sama. Hitungan sebaiknya konstan (simpangan ≤ 1).
2. Latar tetap berkisar 150–170 dan pil 2 tidak makin tersaturasi.
3. Ulangi setelah beberapa menit, karena lampu menghangat dan kecerahannya bisa bergeser.

Opsional: untuk mengurangi pantulan pil 2, turunkan exposure sekitar 10–15% (latar ≈ 140). Kontras pil gelap tetap besar (sekitar 80), sehingga tidak merugikan.

---

## Pertanyaan terbuka

- Apakah `LOCK_CAMERA` di kode sekarang masih 0?
- Sensor kameranya OV2640 atau OV5640?
- Kode terbaru dengan kontrol `delta/as/min/max/bg/open/frames` belum dilihat. Nama konstanta ROI di atas diambil dari `main_v3.cpp`; jika ROI di versi terbaru diatur dengan cara lain, kodenya perlu dibagikan.

## Tawaran lanjutan (belum dibuat)

`main_v4.cpp` dapat memuat:

- endpoint `/stats`: rata-rata, persentil 1 dan 99, dan persen clipping di ROI,
- endpoint `/cam?aec=..&gain=..` untuk mengubah nilai tanpa flash ulang,
- tombol Lock yang menerapkan pengaturan manual penuh,
- persegi pengecualian untuk palang, jika area kiri tray ingin tetap dipakai.
