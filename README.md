# Projek Robot Pemadam Api

Dashboard web untuk mengontrol robot pemadam api lewat **Firebase Realtime Database**, di-hosting di **GitHub Pages**.

## Fitur
- **Mode AUTO**: robot berjalan sendiri mencari titik api dan menyiram otomatis. Kontrol manual dikunci.
- **Mode MANUAL**: kontrol maju, mundur, kiri, kanan, stop, siram air, dan kecepatan motor.
- Status realtime dari robot: sensor api, posisi api, gerakan, pompa, dan robot online/offline.
- Bisa dipakai di HP (tombol sentuh) dan laptop (keyboard `W A S D` / panah, `Spasi` untuk siram).

## Struktur Data Firebase

```
robot/
├── kontrol/            ← ditulis WEBSITE, dibaca ESP32
│   ├── mode        : "auto" | "manual"
│   ├── gerak       : "maju" | "mundur" | "kiri" | "kanan" | "stop"
│   ├── pompa       : true | false
│   └── kecepatan   : 0 - 100   (persen)
│
└── status/             ← ditulis ESP32, dibaca WEBSITE
    ├── api_terdeteksi : true | false
    ├── posisi_api     : "kiri" | "tengah" | "kanan" | "-"
    ├── gerak          : gerakan robot saat ini
    ├── pompa          : true | false
    └── last_seen      : millis()  (kirim tiap 1–3 detik supaya status "Online")
```

### Logika di ESP32
1. Baca `robot/kontrol/mode`.
2. Kalau `"manual"`, jalankan motor sesuai `gerak` dan `kecepatan`, lalu nyalakan/matikan pompa sesuai `pompa`.
3. Kalau `"auto"`, abaikan `gerak` dan `pompa` dari website, lalu jalankan algoritma cari api sendiri berdasarkan sensor.
4. Tulis kondisi robot ke `robot/status/...` secara berkala, termasuk `last_seen`.

## Hosting (GitHub Pages)
Buka **Settings → Pages → Source: Deploy from a branch → `main` / `(root)`**, lalu klik **Save**.
Website akan aktif di `https://asep-presley.github.io/PROJEK_ROBOT_PEMADAM/`

## Catatan keamanan
Database saat ini memakai **test mode**, yang otomatis terkunci setelah sekitar 30 hari. Sebelum itu, ubah Rules di Firebase Console → Realtime Database → Rules.

Website: https://asep-presley.github.io/PROJEK_ROBOT_PEMADAM/
