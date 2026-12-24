# GantungSafe

Sistem monitoring jembatan gantung dengan komunikasi HT. Data dikirim sebagai bunyi biner dari buzzer.

| Node | Fungsi | Kode |
|---|---|---|
| A dan B | Menghitung orang masuk/keluar, mengirim dan menerima data, menampilkan di LCD dan LED | `NodeAB/NodeAB.ino` |
| C | Membaca kemiringan dan getaran (MPU6050), mengirim data | `NodeC_TX/NodeC_TX.ino` |

> Status: Node C sudah mengirim paket (ID 2), tetapi kode Node A/B di repo ini belum memprosesnya.
> Kemiringan dan getaran belum tampil di LCD maupun LED.
> Rangkaian Node C tanpa tombol, tetapi `NodeC_TX.ino` masih menunggu tombol di D8 untuk mengirim.

## Komponen
- **Node A/B (per node):** Arduino Uno/Nano, 2 sensor IR, KY-037, buzzer pasif, LED hijau/kuning/merah + 3 resistor 220 ohm, LCD I2C (0x27), HT
- **Node C:** Arduino Uno/Nano, MPU6050, buzzer pasif, HT
- **Library:** LiquidCrystal_I2C (Node A/B)

## Rangkaian
![Node A/B](docs/rangkaian-node-AB.png)
![Node C](docs/rangkaian-node-C.png)

## Cara pakai
1. Upload `NodeAB.ino` ke Node A. Untuk Node B, ganti `NODE_ID`, `NODE_CODE`, `LCD_COLS`, `LCD_ROWS`.
2. Upload `NodeC_TX.ino` ke Node C. Jaga sensor diam saat kalibrasi.
3. Node A/B: saat hitung mundur 3 detik muncul, tekan dan tahan PTT HT sampai pengiriman selesai.
4. Node C: hanya mengirim, tidak menerima.

Jumlah orang: 0-5 AMAN, 6-10 WASPADA, di atas 10 BAHAYA.

## Format paket (14 bit)
Pembuka 3 bunyi pendek, data, lalu penutup 800 ms. Bit 0 = 100 ms, bit 1 = 300 ms.

| Pengirim | Isi |
|---|---|
| A (0), B (1) | ID 2 bit, saldo orang 8 bit, checksum 4 bit |
| C (2) | ID 2 bit, kemiringan 5 bit (satuan 2 derajat), getaran 3 bit (50 mg per tingkat), checksum 4 bit |
