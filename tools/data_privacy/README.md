# Data Privacy Tools

Script pendukung pengelolaan data suara untuk penelitian simulasi *Wheelchair-Mounted Robotic Arm* (WMRA) berbasis pengenalan suara. Folder ini mendokumentasikan pseudonimisasi dataset, pembuatan sampel publik, dan penghitungan ulang statistik penutur pada pengujian P02 (*Automatic Speech Recognition*, ASR) dan P04 (integrasi ASR dan *command parser*).

Script ini tidak menjalankan ulang inferensi ASR maupun simulasi robot. Data sumber dan hasil pengujian asli dipertahankan.

## Struktur folder

```text
tools/data_privacy/
├── pseudonymize_asr_dataset.py
├── create_public_sample.py
├── recalculate_speaker_stats.py
└── README.md
```

| Script | Fungsi |
| --- | --- |
| `pseudonymize_asr_dataset.py` | Membuat salinan privat dataset dan log CSV P02/P04 dengan identitas berkode serta memverifikasi integritas audio. |
| `create_public_sample.py` | Membuat kandidat sampel publik dari satu penutur berkode dengan metadata terbatas. |
| `recalculate_speaker_stats.py` | Menghitung ulang Corpus WER P02 dan persentase keberhasilan P04 per penutur dan kondisi audio. |

## Persyaratan

- Python 3.10 atau lebih baru; ketiga script menggunakan pustaka standar Python, tanpa dependensi tambahan.
- Metadata final `metadata_asr_final_435x4.csv`, file WAV terkait, dan log CSV final P02/P04.
- File pemetaan identitas privat (`speaker_mapping_PRIVATE.json`) yang disimpan di luar repository.
- Akses sah terhadap dataset penelitian. Dataset lengkap dan pemetaan identitas tidak disertakan dalam repository publik.

Contoh perintah berikut dijalankan dari root repository pada Linux. Sesuaikan path input dengan lokasi data aktual. Gunakan direktori output di luar repository dan di luar direktori input.

## 1. Pseudonimisasi dataset

Dataset final terdiri dari 435 rekaman dasar, masing-masing dalam empat kondisi audio (`clean`, `snr_20db`, `snr_10db`, `snr_5db`), sehingga terdapat 1.740 file WAV. Delapan label awal mewakili tujuh penutur berkode S01–S07. Awalan `S03_A` dan `S03_B` membedakan dua kelompok rekaman dari penutur S03 agar ID audio tetap unik; keduanya tetap memiliki `speaker_id` S03.

File pemetaan privat menggunakan objek JSON dengan label sumber sebagai kunci dan dua atribut per entri: `speaker_id` dan `prefix`. Contoh format berikut bersifat ilustratif, bukan pemetaan identitas penelitian:

```json
{
  "LABEL_CONTOH": {
    "speaker_id": "S01",
    "prefix": "S01"
  }
}
```

### Dry run

```bash
mkdir -p "$HOME/Skripsi_Private"

python tools/data_privacy/pseudonymize_asr_dataset.py \
  --metadata data/audio_dataset/metadata_asr_final_435x4.csv \
  --audio-root data/audio_dataset \
  --logs-root data/test_logs/dosbim2_revision_baru \
  --mapping "$HOME/Skripsi_Private/speaker_mapping_PRIVATE.json" \
  --output "$HOME/Skripsi_Private/dataset_pseudonymized"
```

Dry run memeriksa jumlah data, keunikan ID, kelengkapan pasangan kondisi, ketersediaan audio, kesesuaian log P02/P04, serta indikasi label lama yang masih muncul dalam teks. Dry run tidak menyalin file dan belum memverifikasi hash audio hasil salinan.

Jika terdapat lebih dari satu CSV final yang cocok untuk suatu kondisi, persempit `--logs-root` atau siapkan direktori input yang hanya berisi log final. Jangan menghapus hasil pengujian asli untuk mengatasi duplikasi kandidat.

### Eksekusi

Setelah dry run berhasil, jalankan perintah yang sama dengan menambahkan `--apply`:

```bash
python tools/data_privacy/pseudonymize_asr_dataset.py \
  --metadata data/audio_dataset/metadata_asr_final_435x4.csv \
  --audio-root data/audio_dataset \
  --logs-root data/test_logs/dosbim2_revision_baru \
  --mapping "$HOME/Skripsi_Private/speaker_mapping_PRIVATE.json" \
  --output "$HOME/Skripsi_Private/dataset_pseudonymized" \
  --apply
```

Direktori output tidak boleh sudah ada. Script membuat salinan WAV, mengubah ID dan path pada metadata serta log CSV yang dipilih, dan membandingkan checksum SHA-256 file sumber dengan salinannya. Transkripsi, detail parser, dan nilai evaluasi dalam log tidak diubah. Nama lama yang mungkin muncul dalam teks tetap dilaporkan untuk pemeriksaan manual.

Struktur hasil:

```text
dataset_pseudonymized/
├── audio/<kondisi>/<speaker_id>/*.wav
├── logs/P02/<kondisi>/pengujian_02_asr_transcription.csv
├── logs/P04/<kondisi>/pengujian_04_asr_parser_integration.csv
├── metadata_asr_pseudonymized.csv
├── audio_sha256.csv
└── audit_report.json
```

Untuk menjalankan script berikutnya, buat arsip ZIP privat (memerlukan utilitas `zip` pada Linux):

```bash
(cd "$HOME/Skripsi_Private" && zip -r dataset_pseudonymized.zip dataset_pseudonymized)
```

Gunakan nama arsip baru apabila arsip tersebut sudah ada agar hasil lama tidak tertimpa atau tercampur.

## 2. Pembuatan kandidat sampel publik

```bash
python tools/data_privacy/create_public_sample.py \
  --input "$HOME/Skripsi_Private/dataset_pseudonymized.zip" \
  --output "$HOME/Skripsi_Private/dataset_sample_S03_candidate.zip" \
  --speaker S03
```

Secara default, script memilih satu rekaman dasar per kombinasi kelas perintah, variasi, dan teks perintah, berdasarkan nomor pengulangan terkecil, kemudian urutan ID. Tiga rekaman turunan dengan derau dari rekaman dasar yang sama turut disertakan. Untuk S03, hasil pemilihan adalah 24 rekaman dasar dan 96 WAV yang mencakup 12 kelas perintah dan 24 teks perintah unik. Audio berformat PCM WAV 16 kHz, mono, 16-bit.

Output berisi audio, `metadata_public.csv`, `audio_sha256.csv`, `audit_public_sample.json`, serta `README.md` paket dataset. Script memeriksa checksum, format WAV, pasangan kondisi, dan integritas ZIP. Metadata demografi, catatan internal, waktu perekaman, pemetaan identitas, formulir persetujuan, serta log pengujian tidak disertakan.

Opsi `--all` tersedia untuk mengambil seluruh pasangan rekaman dari penutur yang dipilih, tetapi bukan konfigurasi sampel penelitian ini. Jangan menggunakannya untuk memperluas publikasi tanpa izin yang sesuai. File output tidak boleh sudah ada.

**Paket kandidat bukan izin publikasi.** Publikasi dibatasi pada sampel S03 setelah persetujuan, pemeriksaan isi suara, hak penggunaan sumber derau, dan konfirmasi prosedur etika. Sampel bukan dataset evaluasi lengkap P02/P04.

## 3. Penghitungan ulang statistik per penutur

```bash
python tools/data_privacy/recalculate_speaker_stats.py \
  "$HOME/Skripsi_Private/dataset_pseudonymized.zip" \
  --output "$HOME/Skripsi_Private/speaker_statistics"
```

Script menggunakan metadata berkode dan log CSV P02/P04 dalam arsip privat. Script memvalidasi 435 rekaman per kondisi, tujuh kode penutur, keterkaitan ID, serta kesesuaian nilai S, D, I, dan N pada kedua log.

Corpus *Word Error Rate* (WER) dihitung sebagai `(S + D + I) / N × 100%`, dengan S = substitusi, D = penghapusan, I = penyisipan, dan N = jumlah kata referensi. Nilai gabungan penutur dihitung dari penjumlahan komponen kesalahan dan jumlah kata, bukan rata-rata persentase WER dari label awal. Persentase keberhasilan P04 dihitung dari jumlah baris berstatus `Berhasil` dibagi jumlah rekaman dalam kelompok.

Output: `speaker_statistics_P02_P04.csv` (28 baris penutur-kondisi dan 4 baris total kondisi). File output CSV tidak boleh sudah ada. Tidak ada inferensi ASR atau pengujian parser baru pada tahap ini.

## Kebijakan privasi dan penyimpanan

Pseudonimisasi mengganti label identitas, tetapi tidak menghilangkan kemungkinan identifikasi dari karakteristik suara. Dataset berkode lengkap tetap merupakan data dengan akses terbatas. Simpan dataset asli, dataset berkode lengkap, log internal, pemetaan identitas, dan informed consent di penyimpanan privat. Hanya data yang telah diperiksa dan diizinkan untuk publikasi yang boleh dibagikan.

Repository ini menyimpan source code dan dokumentasi teknis, bukan data suara pribadi. File statistik disimpan pada dokumentasi hasil penelitian di Google Drive; akses publiknya bergantung pada audit privasi. Formulir persetujuan dan pemetaan identitas tidak dipublikasikan. Jangan menyertakan path absolut pribadi atau label identitas asli dalam commit, tangkapan layar, contoh log, maupun dokumentasi publik.

Contoh aturan tambahan untuk `.gitignore` di root repository:

```gitignore
# Private research data and generated artifacts
**/speaker_mapping_PRIVATE.json
**/dataset_pseudonymized/
**/dataset_pseudonymized.zip
**/dataset_sample_S03_candidate.zip
**/speaker_statistics/
**/speaker_statistics_P02_P04.csv
**/informed_consent/
```

`.gitignore` tidak menghapus file yang sudah tercatat dalam riwayat Git. Periksa file yang akan di-commit dan riwayat repository sebelum publikasi.

## Batasan

Script dirancang untuk struktur dan ukuran dataset final penelitian ini, bukan sebagai alat pseudonimisasi universal. Ringkasan JSON/Markdown lama, dokumentasi visual, log lain, dan isi rekaman harus diperiksa secara terpisah. Pemeriksaan teknis tidak menggantikan persetujuan penutur, evaluasi etika, maupun audit izin akses Google Drive.
