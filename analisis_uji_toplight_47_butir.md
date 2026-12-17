# Analisis Uji Top-Light (47 Butir Beras) – `main_v3`

## Asumsi

- Ketiga uji berisi 47 butir yang sama dalam formasi berbeda.
- Tiap uji memakai pasangan `/mask` + `/debug`.
- Angka firmware dihitung dari mask, karena mask adalah output nyata segmentasi `main_v3`.
- Parameter yang diasumsikan: `A_SINGLE = 110`, `MIN_AREA = 50`.
- Log serial dari uji yang sama sudah tersedia dan dianalisis di bagian "Temuan dari Log Serial". Hitungan dari mask cocok dengan log, jadi asumsi parameter di atas terkonfirmasi.

## Ringkasan Hasil

| Uji | Perkiraan `/count` v3 | Selisih dari 47 | Gambaran mask |
|---|---|---|---|
| 1 (menggerombol) | 10 | −37 | hanya goresan tipis |
| 2 | 35 | −12 | butir terpisah bersih |
| 3 | 34 | −13 | butir terpisah bersih |

## Uji 2 dan 3: segmentasi sudah bagus, kalibrasi luasnya yang meleset

Mask menunjukkan butir tersegmentasi satu per satu dengan bentuk memanjang yang rapi. Masalahnya ada di dua konstanta setelah segmentasi:

- **`A_SINGLE = 110` terlalu besar.** Total luas foreground dibagi 47 butir menghasilkan sekitar **61–65 px per butir**, dan median blob sekitar 71–78 px. Dua butir yang menyatu (~130–170 px) dibulatkan ke 1 pil, sehingga hasilnya kurang.
- **`MIN_AREA = 50` membuang butir yang terpotong.** Uji 2 kehilangan 3 fragmen dan uji 3 kehilangan 7 fragmen.

Hitungan dari mask yang sama setelah dua konstanta diubah:

| `MIN_AREA` | `A_SINGLE` | Uji 2 | Uji 3 |
|---|---|---|---|
| 50 | 110 (sekarang) | 35 | 34 |
| 40 | 60 | 44 | 47 |
| 30 | 65 | 45 | 48 |
| 30 | 60 | 46 | 50 |

**Rekomendasi:** `A_SINGLE ≈ 60–65` dan `MIN_AREA ≈ 30–40`. Hasilnya sudah mendekati 47.

Catatan: ini hasil kalibrasi pada data yang sama, tanpa data uji terpisah. Angka ini juga dihitung dari frame awal yang hasilnya paling tinggi. Log menunjukkan hitungan turun pada frame-frame berikutnya (lihat bagian berikut), jadi **stabilkan kamera dulu, baru kalibrasi**. Setelah menyetel, uji lagi pada formasi baru.

## Uji 1: bukan masalah konstanta

Mask uji 1 hanya berisi goresan tipis (total foreground 1.567 px, sekitar 33 px per butir) dan 25 fragmen kecil. Butir menempel rapat di tengah dengan kontras rendah, sehingga yang tertangkap hanya bayangan di antara butir, bukan badan butirnya. Menurunkan `A_SINGLE` tidak menolong: kombinasi paling longgar pun hanya menghasilkan 29.

Dua hal yang bisa dicoba:

1. **Perbaikan fisik.** Sebar butir agar tidak bersentuhan dan pakai latar matte yang lebih gelap. Dari atas, butir yang menumpuk atau menempel rapat tidak bisa dihitung andal. Ini sejalan dengan konsep penuang yang menyebar pil satu lapis.
2. **Turunkan `DELTA` dari 12 ke 8–10.** Periksa lewat `/mask` apakah badan butir ikut terisi, bukan hanya tepinya.

Saran `DELTA` hanya berupa arah dan belum terverifikasi. Frame firmware tidak bisa direplikasi dari JPEG debug, karena `/mask` dan `/debug` adalah dua request dengan frame berbeda dan JPEG debug kontrasnya lebih lunak. Nilai `DELTA` terbaik harus dicari langsung di perangkat.

## Temuan dari Log Serial

### Memetakan log ke request

`mask_handler` tidak mencetak `fg=`, sedangkan `debug_handler` mencetaknya. Jadi baris tanpa `fg=0` adalah `/mask` dan baris dengan `fg=0` adalah `/debug`. Tidak ada panggilan `/count` di log ini.

| Uji | Urutan hasil (M = `/mask`, D = `/debug`) |
|---|---|
| 1 (menggerombol) | M 12, M 12, M 10, D 9, D 10, D 10, M 9 |
| 2 | M 33, M 35, D 30, D 29, M 27, M 28 |
| 3 | M 34, M 34, D 30, D 27 |

Hitungan mask pertama tiap uji (12, 33–35, 34) cocok dengan perkiraan dari gambar mask (10, 35, 34).

### Hasil turun terus dalam adegan yang sama

Pada ketiga uji, hitungan menurun dari request pertama ke terakhir, padahal butirnya diam:

- Uji 1: 12 → 9
- Uji 2: 35 → 27
- Uji 3: 34 → 27

Arah penurunannya konsisten, bukan acak. **Hipotesis (belum terbukti):** auto exposure, gain, atau white balance masih menyesuaikan diri, sehingga kontras butir terhadap latar berubah dan sebagian butir turun di bawah `DELTA`.

Dampaknya: selisih ±3–8 butir pada adegan yang sama lebih besar daripada efek menyetel `A_SINGLE` dan `MIN_AREA`. Karena itu kestabilan kamera harus dibereskan lebih dulu.

### Catatan log

`blob=0` pada baris `/mask` dan `/count` hanya kosmetik. Wrapper hanya mengisi jumlah blob bila array `pts` diberikan, sedangkan `/mask` tidak memberikannya. Hitungannya tidak terpengaruh. Pada `/debug`, rasio blob terhadap hitungan (26 blob → 29–30 pil; 8–9 blob → 9–10 pil) menunjukkan hampir semua blob terdeteksi sebagai 1 butir.

## Urutan Langkah yang Disarankan

1. Set `#define LOCK_CAMERA 1`, lalu ulangi uji yang sama. Jika hitungan berhenti menurun, hipotesis auto-exposure terbukti. Nilai `set_aec_value` dan `set_agc_gain` mungkin perlu disesuaikan agar gambar tidak terlalu gelap atau terang.
2. Ambil 5 frame berturut-turut per formasi dan catat semuanya. Rentang antar-frame adalah batas akurasi yang realistis.
3. Setelah stabil, setel `A_SINGLE` dan `MIN_AREA`, dengan median beberapa frame sebagai acuan.
4. Pakai median beberapa frame di firmware sebelum angka ditampilkan.

## Catatan Lain

- **Hasil antar-frame bisa bervariasi.** Ambil 3–5 frame berturut-turut dan pakai median sebelum menampilkan angka.
- **Titik di `/debug` hanya satu per blob.** Blob yang dihitung lebih dari 1 pil tetap hanya diberi satu titik, sehingga jumlah titik lebih sedikit dari `/count`. Opsi perbaikan: beri warna kuning dan label jumlah untuk blob multi-pil.

## Tawaran Lanjutan

`main_v4.cpp` (belum dibuat) dapat memuat:

- median dari N frame di `/count`,
- endpoint `/calibrate?n=47`: dari satu foto berisi jumlah butir yang diketahui, hitung `A_SINGLE` otomatis dari total luas foreground dibagi jumlah butir,
- log yang menampilkan jumlah blob dengan benar,
- titik debug berwarna kuning dan berlabel untuk blob multi-pil.

Sebaiknya tunggu hasil uji dengan `LOCK_CAMERA 1` dulu, supaya yang dikalibrasi adalah gambar yang sudah stabil.
