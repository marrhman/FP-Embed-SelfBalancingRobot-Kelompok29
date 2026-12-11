#pragma once

#include <Arduino.h>

// Halaman dashboard web (HTML + CSS + JS), disimpan di flash.
// Dikirim oleh handleRoot() di main.cpp.

const char webpage[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RobotGroup29</title>

<style>
/* ---------- Dasar ---------- */

* { box-sizing: border-box; }

body {
    font-family: Arial, sans-serif;
    font-size: 15px;
    line-height: 1.5;
    background: #f4f4f4;
    color: #222;
    margin: 0;
    padding-bottom: 90px; /* ruang untuk tombol darurat */
}

main, .bar {
    max-width: 720px;
    margin: auto;
    padding: 0 14px;
}

h2 { font-size: 17px; margin: 0 0 4px; }
p  { margin: 0 0 12px; }
ol { margin: 0 0 12px; padding-left: 22px; }
li { margin-bottom: 6px; }

.note { color: #5c5c5c; font-size: 13px; }

.card {
    background: #fff;
    border: 1px solid #ddd;
    border-radius: 8px;
    padding: 16px;
    margin-bottom: 14px;
}

/* ---------- Bagian atas ---------- */

header {
    position: sticky;
    top: 0;
    z-index: 2;
    background: #fff;
    border-bottom: 1px solid #ddd;
    margin-bottom: 14px;
}

.top {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 10px;
    padding-top: 10px;
}

.top strong { font-size: 18px; }

#link { font-size: 13px; }
#link.off { color: #b00020; font-weight: bold; }

.summary {
    display: flex;
    gap: 20px;
    font-size: 13px;
    color: #5c5c5c;
    padding: 4px 0 8px;
}

.summary b { color: #222; }

nav { display: flex; }

nav button {
    flex: 1;
    border: 0;
    border-bottom: 3px solid transparent;
    border-radius: 0;
    padding: 10px 2px;
    min-height: 44px;
    color: #5c5c5c;
    background: none;
}

nav button[aria-selected=true] {
    border-color: #222;
    color: #222;
    font-weight: bold;
}

section { display: none; }
section.show { display: block; }

/* ---------- Tombol ---------- */

button {
    width: 100%;
    min-height: 48px;
    padding: 10px;
    font: inherit;
    color: #222;
    background: #fff;
    border: 1px solid #222;
    border-radius: 5px;
    cursor: pointer;
    touch-action: manipulation;
    -webkit-tap-highlight-color: transparent;
}

button:focus-visible, input:focus-visible {
    outline: 3px solid #888;
    outline-offset: 2px;
}

button.main { background: #222; color: #fff; }

/* Pilihan yang sedang aktif */
button[aria-pressed=true] {
    background: #222;
    color: #fff;
    font-weight: bold;
}

@media (hover: hover) {
    button:hover:enabled { background: #eee; }
    button.main:hover:enabled,
    button[aria-pressed=true]:hover:enabled { background: #444; }
}

/* Sedang ditekan */
button:active:enabled, button.held, button.held:hover:enabled {
    background: #222;
    color: #fff;
    transform: scale(.96);
}

button.main:active:enabled { background: #777; }

button:disabled {
    background: #eee;
    color: #767676;
    border-color: #ccc;
    cursor: not-allowed;
}

/* Hasil setelah diklik */
button.busy, button.busy:hover:enabled {
    background: #ddd;
    color: #222;
    border: 1px dashed #222;
    cursor: wait;
}

button.ok, button.ok:hover:enabled {
    background: #fff;
    color: #1b6e36;
    border: 2px solid #1b6e36;
    font-weight: bold;
}

button.fail, button.fail:hover:enabled {
    background: #fff;
    color: #b00020;
    border: 2px solid #b00020;
    font-weight: bold;
}

.row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 10px; }
.row.three { grid-template-columns: 1fr 1fr 1fr; }
.row:last-child { margin-bottom: 0; }

/* ---------- Tombol arah ---------- */

.pad {
    display: grid;
    grid-template-columns: 1fr 1fr 1fr;
    gap: 10px;
    max-width: 380px;
    margin: 0 auto;
}

.pad button {
    min-height: 72px;
    touch-action: none;
    user-select: none;
    -webkit-user-select: none;
}

.pad [data-move=FORWARD]  { grid-column: 2; grid-row: 1; }
.pad [data-move=LEFT]     { grid-column: 1; grid-row: 2; }
.pad #stop                { grid-column: 2; grid-row: 2; }
.pad [data-move=RIGHT]    { grid-column: 3; grid-row: 2; }
.pad [data-move=BACKWARD] { grid-column: 2; grid-row: 3; }

/* ---------- Angka dan daftar ---------- */

.stats {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(140px, 1fr));
    gap: 10px;
}

.stats div {
    background: #f4f4f4;
    border-radius: 5px;
    padding: 10px 12px;
}

.stats span { display: block; font-size: 13px; color: #5c5c5c; }
.stats b { font-size: 18px; font-variant-numeric: tabular-nums; }

.list { list-style: none; padding: 0; margin: 0 0 12px; }

.list li {
    display: flex;
    justify-content: space-between;
    gap: 12px;
    padding: 7px 0;
    margin: 0;
    border-bottom: 1px solid #eee;
}

.list b { text-align: right; }
.good { color: #1b6e36; }
.warn { color: #b00020; }

#log { max-height: 260px; overflow-y: auto; font-size: 14px; }
#log li { justify-content: flex-start; }
#log time { color: #5c5c5c; min-width: 62px; font-variant-numeric: tabular-nums; }

/* ---------- Grafik ---------- */

canvas { display: block; width: 100%; height: 190px; touch-action: pan-y; }

.legend { display: flex; flex-wrap: wrap; gap: 4px 18px; font-size: 13px; margin-bottom: 6px; }
.legend i { display: inline-block; width: 22px; border-top: 2px solid #222; vertical-align: middle; margin-right: 6px; }
.legend i.dash { border-top: 2px dashed #777; }
.legend b { font-variant-numeric: tabular-nums; }

/* ---------- Isian ---------- */

label { display: block; font-size: 14px; }

input[type=number] {
    width: 100%;
    min-height: 44px;
    padding: 8px 10px;
    font: inherit;
    border: 1px solid #999;
    border-radius: 5px;
    margin: 3px 0 10px;
}

.check { display: flex; gap: 10px; align-items: center; min-height: 44px; }
.check input { width: 20px; height: 20px; accent-color: #222; }

/* ---------- Panduan ---------- */

details + details { border-top: 1px solid #ddd; }
summary { cursor: pointer; padding: 14px 0; font-weight: bold; }

table { width: 100%; border-collapse: collapse; font-size: 14px; margin-bottom: 12px; }
th, td { text-align: left; vertical-align: top; padding: 8px 8px 8px 0; border-bottom: 1px solid #ddd; }

/* ---------- Pesan dan tombol darurat ---------- */

#toast {
    position: fixed;
    left: 50%;
    bottom: 86px;
    transform: translateX(-50%);
    z-index: 3;
    width: max-content;
    max-width: 90%;
    background: #222;
    color: #fff;
    border-radius: 5px;
    padding: 10px 16px;
    visibility: hidden;
}

#toast.show { visibility: visible; }
#toast.error { background: #b00020; }

footer {
    position: fixed;
    bottom: 0;
    left: 0;
    right: 0;
    z-index: 2;
    background: #fff;
    border-top: 1px solid #ddd;
    padding: 10px 0;
}

#estop, #estop:hover:enabled {
    background: #b00020;
    border: 1px solid #b00020;
    color: #fff;
    font-weight: bold;
    min-height: 54px;
}

#estop:active:enabled, #estop.busy { background: #6d0014; }
#estop.ok { background: #fff; color: #1b6e36; border-color: #1b6e36; }
</style>
</head>

<body>

<header>
<div class="bar">
    <div class="top">
        <strong>RobotGroup29</strong>
        <span id="link" role="status">Menghubungkan...</span>
    </div>

    <div class="summary">
        <span>Motor <b id="sumMode">-</b></span>
        <span>Sudut <b id="sumAngle">-</b></span>
        <span>Gerak <b id="sumMove">-</b></span>
    </div>

    <nav role="tablist">
        <button role="tab" data-tab="kontrol">Kontrol</button>
        <button role="tab" data-tab="monitor">Monitor</button>
        <button role="tab" data-tab="setelan">Setelan</button>
        <button role="tab" data-tab="panduan">Panduan</button>
    </nav>
</div>
</header>

<main>

<!-- ==================== KONTROL ==================== -->

<section id="kontrol">

<div class="card">
    <h2>Keseimbangan</h2>
    <p class="note" id="armHint">-</p>

    <ul class="list" id="ready"></ul>

    <div class="row">
        <button class="main" id="arm">ARM (nyalakan)</button>
        <button id="disarm">DISARM (matikan)</button>
    </div>
</div>

<div class="card">
    <h2>Gerakkan robot</h2>
    <p class="note" id="moveHint">-</p>

    <div class="pad">
        <button data-move="FORWARD">Maju</button>
        <button data-move="LEFT">Kiri</button>
        <button id="stop">Diam</button>
        <button data-move="RIGHT">Kanan</button>
        <button data-move="BACKWARD">Mundur</button>
    </div>
</div>

</section>

<!-- ==================== MONITOR ==================== -->

<section id="monitor">

<div class="card">
    <h2>Kemiringan (derajat)</h2>
    <p class="note">Robot stabil jika garis sudut menempel pada garis target.</p>
    <div class="legend">
        <span><i></i>Sudut <b id="lgAngle">-</b></span>
        <span><i class="dash"></i>Target <b id="lgTarget">-</b></span>
    </div>
    <canvas id="chartAngle" role="img" aria-label="Grafik sudut dan target"></canvas>
</div>

<div class="card">
    <h2>Tenaga motor (PWM)</h2>
    <p class="note">Batasnya 255. Jika sering menyentuh batas, motor tidak sanggup lagi mengoreksi.</p>
    <div class="legend">
        <span><i></i>Kiri <b id="lgLeft">-</b></span>
        <span><i class="dash"></i>Kanan <b id="lgRight">-</b></span>
    </div>
    <canvas id="chartMotor" role="img" aria-label="Grafik PWM motor kiri dan kanan"></canvas>
</div>

<div class="card">
    <div class="row three">
        <button data-range="10">10 detik</button>
        <button data-range="30">30 detik</button>
        <button data-range="60">60 detik</button>
    </div>
    <div class="row">
        <button id="pause" aria-pressed="false">Jeda grafik</button>
        <button id="csv">Unduh CSV</button>
    </div>
</div>

<div class="card">
    <h2>Performa</h2>
    <div class="stats">
        <div><span>Simpangan rata-rata</span><b id="rms">-</b></div>
        <div><span>Kecepatan miring</span><b id="gyro">-</b></div>
        <div><span id="runLabel">Lama berdiri terakhir</span><b id="run">-</b></div>
        <div><span>Rekor berdiri</span><b id="best">-</b></div>
        <div><span>Jumlah jatuh</span><b id="falls">-</b></div>
        <div><span>Output PID</span><b id="pid">-</b></div>
    </div>
</div>

<div class="card">
    <h2>Kesehatan sistem</h2>
    <ul class="list" id="health"></ul>
</div>

<div class="card">
    <h2>Catatan kejadian</h2>
    <p class="note">Waktu dihitung sejak robot dinyalakan. Terbaru di atas.</p>
    <ul class="list" id="log"></ul>
</div>

</section>

<!-- ==================== SETELAN ==================== -->

<section id="setelan">

<div class="card">
    <h2>1. Arah roda dan sensor</h2>
    <p class="note">Wajib dicek sebelum ARM pertama. Angkat robot, lalu tekan tiap tombol.
    Roda berputar 0,7 detik. Jika arahnya salah, centang pembalik di bawahnya.</p>

    <div class="row">
        <button data-test="L" data-dir="1">Kiri maju</button>
        <button data-test="R" data-dir="1">Kanan maju</button>
        <button data-test="L" data-dir="-1">Kiri mundur</button>
        <button data-test="R" data-dir="-1">Kanan mundur</button>
    </div>

    <label class="check"><input type="checkbox" data-inv="invL"> Balik roda kiri</label>
    <label class="check"><input type="checkbox" data-inv="invR"> Balik roda kanan</label>
    <label class="check"><input type="checkbox" data-inv="invI"> Balik sensor kemiringan</label>
    <label class="check"><input type="checkbox" data-inv="invT"> Tukar belok kiri dan kanan</label>
</div>

<div class="card">
    <h2>2. Titik tegak</h2>
    <p class="note">Sudut saat robot seimbang alami. Pegang robot sampai terasa tidak berat ke
    depan maupun ke belakang, lalu tekan "Pakai sudut sekarang".</p>

    <div class="row">
        <button id="level">Pakai sudut sekarang</button>
        <button id="calibrate">Kalibrasi gyro</button>
    </div>

    <label>Titik tegak (-10 sampai 10 derajat)
        <input type="number" id="sp" step="any" min="-10" max="10"></label>

    <button id="saveSp">Simpan titik tegak</button>
</div>

<div class="card">
    <h2>3. PID otomatis (Auto-Tune)</h2>
    <p class="note" id="mlText">-</p>

    <div class="row">
        <button data-auto="on">Otomatis</button>
        <button data-auto="off">Manual</button>
    </div>

    <ul class="list">
        <li>PID yang sudah dicoba <b id="tried">-</b></li>
        <li>Ditandai buruk <b id="bad">-</b></li>
    </ul>

    <button data-auto="reset">Hapus data belajar</button>
</div>

<div class="card">
    <h2>4. PID manual</h2>
    <p class="note">Dipakai robot sekarang: <b id="gains">-</b><br>
    Menerapkan nilai di sini akan mematikan mode otomatis.</p>

    <div class="row three">
        <label>Kp (0-100) <input type="number" id="kp" step="any" min="0" max="100"></label>
        <label>Ki (0-300) <input type="number" id="ki" step="any" min="0" max="300"></label>
        <label>Kd (0-50) <input type="number" id="kd" step="any" min="0" max="50"></label>
    </div>

    <button class="main" id="savePid">Terapkan PID</button>
</div>

<div class="card">
    <h2>5. Kecepatan gerak</h2>
    <p class="note">Mulai dari nilai kecil. Terlalu besar membuat robot jatuh saat bergerak.</p>

    <div class="row">
        <label>Maju/mundur (0,5-6 derajat)
            <input type="number" id="drv" step="any" min="0.5" max="6"></label>
        <label>Belok (10-100 PWM)
            <input type="number" id="trn" step="any" min="10" max="100"></label>
    </div>

    <button id="saveMove">Simpan kecepatan</button>
</div>

</section>

<!-- ==================== PANDUAN ==================== -->

<section id="panduan">

<div class="card">
    <h2>Mulai cepat</h2>
    <ol>
        <li><b>Nyalakan robot dan biarkan diam</b> sekitar 2 detik, karena gyro sedang dikalibrasi.</li>
        <li><b>Cek arah roda dan sensor</b> di Setelan bagian 1. Cukup sekali.</li>
        <li><b>Pegang robot tegak</b> di lantai yang rata dan lapang.</li>
        <li><b>Buka Kontrol.</b> Tunggu semua syarat "Siap", tekan ARM, lalu lepaskan robot perlahan.</li>
        <li><b>Jika jatuh</b>, motor mati sendiri. Tegakkan, lalu ARM lagi. Auto-Tune akan mencoba PID lain.</li>
        <li><b>Jika berdiri lebih dari 10 detik</b>, tekan DISARM agar PID itu dicatat berhasil.</li>
        <li><b>Ulangi</b> sampai Setelan bagian 3 menampilkan "PID stabil ditemukan".</li>
    </ol>
    <p><b>Penting:</b> tekan DISARM sebelum mengangkat robot. Jika tidak, robot mengira
    dirinya jatuh dan menandai PID yang bagus sebagai buruk.</p>
</div>

<div class="card">

<details>
<summary>Arti setiap tombol</summary>
<table>
<tr><th>Tombol</th><th>Fungsi</th></tr>
<tr><td>ARM</td><td>Menyalakan motor. Robot mulai menyeimbangkan diri.</td></tr>
<tr><td>DISARM</td><td>Mematikan motor. Robot akan rebah, jadi pegang dulu.</td></tr>
<tr><td>Maju, Mundur, Kiri, Kanan</td><td>Tekan dan tahan untuk bergerak. Lepas untuk berhenti.</td></tr>
<tr><td>Diam</td><td>Berhenti bergerak, tetapi robot tetap berdiri seimbang.</td></tr>
<tr><td>Berhenti darurat</td><td>Memutus motor seketika. Percobaan ini tidak dinilai Auto-Tune.</td></tr>
</table>
<p class="note">Di komputer: tombol panah untuk bergerak, Esc untuk berhenti darurat.</p>
</details>

<details>
<summary>Cara cek arah roda dan sensor</summary>
<ol>
    <li>Angkat robot agar roda bebas. Pastikan DISARM.</li>
    <li>Tekan "Kiri maju". Jika roda kiri berputar mundur, centang "Balik roda kiri". Lakukan juga untuk kanan.</li>
    <li>Pilih PID Manual, tegakkan robot sambil tetap diangkat, lalu tekan ARM.</li>
    <li>Miringkan ke depan sekitar 10 derajat. Kedua roda harus berputar maju, seperti mengejar
    arah jatuh. Jika mundur, tekan DISARM dan centang "Balik sensor kemiringan".</li>
    <li>Tekan DISARM, lalu pilih PID Otomatis lagi.</li>
</ol>
</details>

<details>
<summary>Cara menyetel PID manual</summary>
<p>Ubah satu nilai setiap kali, sedikit demi sedikit, dengan urutan ini:</p>
<ol>
    <li><b>Kp</b> (kekuatan koreksi). Naikkan sampai robot melawan saat didorong dan mulai bergoyang cepat, lalu turunkan sedikit.</li>
    <li><b>Kd</b> (peredam). Naikkan sampai goyangan hilang. Jika motor bergetar atau berdengung, turunkan.</li>
    <li><b>Ki</b> (koreksi simpangan). Naikkan jika robot terus melaju ke satu arah. Motor TT umumnya butuh Ki cukup besar.</li>
</ol>
<table>
<tr><th>Gejala</th><th>Coba</th></tr>
<tr><td>Jatuh pelan, koreksi lemah</td><td>Naikkan Kp</td></tr>
<tr><td>Bergoyang cepat maju-mundur</td><td>Turunkan Kp atau naikkan Kd</td></tr>
<tr><td>Motor bergetar atau berisik</td><td>Turunkan Kd</td></tr>
<tr><td>Melaju terus lalu jatuh</td><td>Naikkan Ki, atau perbaiki titik tegak</td></tr>
<tr><td>Ayunan lambat yang membesar</td><td>Turunkan Ki</td></tr>
</table>
</details>

<details>
<summary>Cara kerja Auto-Tune</summary>
<p>Setiap ARM adalah satu percobaan. PID yang membuat robot jatuh ditandai buruk, dan nilai di
sekitarnya dihindari. PID yang bertahan minimal 10 detik dicatat berhasil. Jika sudah cukup
stabil, PID itu dipakai terus. Data tidak hilang saat robot dimatikan.</p>
<p>Hapus data belajar jika baterai, roda, atau susunan berat robot diubah.</p>
</details>

<details>
<summary>Cara membaca Monitor</summary>
<table>
<tr><th>Data</th><th>Artinya</th></tr>
<tr><td>Simpangan rata-rata</td><td>Jarak sudut dari target. Makin kecil makin stabil.</td></tr>
<tr><td>Kecepatan kontrol</td><td>Seharusnya sekitar 200 kali per detik.</td></tr>
<tr><td>Jeda terlama</td><td>Normalnya sekitar 5 ms. Di atas 10 ms, keseimbangan bisa terganggu.</td></tr>
<tr><td>Sinyal WiFi</td><td>Mendekati 0 berarti kuat. Di bawah -75 dBm mudah terputus.</td></tr>
</table>
</details>

<details>
<summary>Jika ada masalah</summary>
<table>
<tr><th>Masalah</th><th>Solusi</th></tr>
<tr><td>Tombol ARM abu-abu</td><td>Lihat daftar syarat di atas tombol.</td></tr>
<tr><td>IMU terputus</td><td>Cek kabel: SDA ke GPIO 21, SCL ke GPIO 20, VCC ke 3V3, GND.</td></tr>
<tr><td>Sudut berubah saat robot diam</td><td>Letakkan diam, lalu tekan "Kalibrasi gyro".</td></tr>
<tr><td>Langsung terbanting saat ARM</td><td>Arah roda atau sensor terbalik. Ulangi cek arah.</td></tr>
<tr><td>Roda tidak berputar</td><td>Cek baterai, kabel L298N, dan jumper ENA/ENB yang harus dilepas.</td></tr>
<tr><td>Koneksi terputus</td><td>Dekatkan HP, pastikan satu jaringan WiFi dengan robot.</td></tr>
</table>
</details>

</div>
</section>

</main>

<div id="toast" role="alert"></div>

<footer>
<div class="bar"><button id="estop">BERHENTI DARURAT</button></div>
</footer>

<script>
"use strict";

const $ = id => document.getElementById(id);
const all = selector => [...document.querySelectorAll(selector)];
const text = (id, value) => { $(id).textContent = value; };
const sleep = ms => new Promise(done => setTimeout(done, ms));
const vibrate = () => { if (navigator.vibrate) navigator.vibrate(20); };

let data = null;      // status terakhir dari robot
let online = false;

// ------------------------------------------------------------
// Komunikasi
// ------------------------------------------------------------

async function call(url) {
    const abort = new AbortController();
    const timer = setTimeout(() => abort.abort(), 3000);
    let response, body;

    try {
        response = await fetch(url, { signal: abort.signal });
        body = await response.text();
    } catch (error) {
        throw new Error("Robot tidak merespons");
    } finally {
        clearTimeout(timer);
    }

    if (!response.ok) throw new Error(body);
    return body;
}

let toastTimer;

function toast(message, isError) {
    $("toast").textContent = message;
    $("toast").className = "show" + (isError ? " error" : "");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { $("toast").className = ""; }, isError ? 4000 : 2000);
}

// ------------------------------------------------------------
// Umpan balik tombol: Mengirim... -> Berhasil / Gagal
// ------------------------------------------------------------

async function run(button, task) {
    if (button.dataset.running) return;

    const label = button.textContent;
    button.dataset.running = "1";
    button.classList.add("busy");
    button.textContent = "Mengirim...";
    vibrate();

    let result;

    try {
        toast(await task());
        result = "ok";
    } catch (error) {
        toast(error.message, true);
        result = "fail";
    }

    button.classList.replace("busy", result);
    button.textContent = result === "ok" ? "Berhasil" : "Gagal";
    await sleep(900);

    button.classList.remove(result);
    button.textContent = label;
    delete button.dataset.running;
    render();
}

function onClick(button, task) {
    button.addEventListener("click", () => run(button, task));
}

// Tombol yang sedang memproses dibiarkan sampai selesai.
function enable(button, allowed) {
    if (!button.dataset.running) button.disabled = !allowed;
}

// ------------------------------------------------------------
// Tab
// ------------------------------------------------------------

function showTab(name) {
    if (!all("section").some(s => s.id === name)) name = "kontrol";

    releaseMove();
    all("section").forEach(s => s.classList.toggle("show", s.id === name));
    all("nav button").forEach(b => b.setAttribute("aria-selected", b.dataset.tab === name));
    history.replaceState(null, "", "#" + name);
    scrollTo(0, 0);
    drawCharts();
}

all("nav button").forEach(b => b.addEventListener("click", () => showTab(b.dataset.tab)));

// ------------------------------------------------------------
// Kontrol
// ------------------------------------------------------------

onClick($("arm"), () => call("/arm"));
onClick($("disarm"), () => call("/disarm"));

// Darurat: diulang sampai berhasil (maksimal 5 kali).
async function emergencyStop() {
    releaseMove();

    for (let i = 0; i < 5; i++) {
        try { return await call("/disarm?estop=1"); }
        catch (error) { await sleep(150); }
    }

    throw new Error("GAGAL BERHENTI, robot tidak merespons. Matikan saklar!");
}

onClick($("estop"), emergencyStop);

// Tekan dan tahan: perintah diulang selama tombol ditahan.
let held = null;
let wakeUp = () => {};

async function pressMove(button) {
    if (held || button.disabled) return;

    held = button;
    button.classList.add("held");
    vibrate();

    try {
        while (held === button) {
            await call("/command?value=" + button.dataset.move);
            if (held !== button) break;
            await Promise.race([sleep(200), new Promise(done => { wakeUp = done; })]);
        }
    } catch (error) {
        toast(error.message, true);
        if (held === button) releaseMove();
    }

    // Jangan kirim STOP jika tombol lain sudah ditekan.
    if (!held) call("/command?value=STOP").catch(() => {});
}

function releaseMove() {
    if (!held) return;
    held.classList.remove("held");
    held = null;
    wakeUp();
}

all("[data-move]").forEach(button => {
    button.addEventListener("pointerdown", event => {
        event.preventDefault();
        button.setPointerCapture(event.pointerId);
        pressMove(button);
    });

    for (const name of ["pointerup", "pointercancel", "lostpointercapture"])
        button.addEventListener(name, () => { if (held === button) releaseMove(); });

    button.addEventListener("contextmenu", event => event.preventDefault());
});

onClick($("stop"), async () => {
    releaseMove();
    await call("/command?value=STOP");
    return "Robot diam di tempat";
});

const KEYS = { ArrowUp: "FORWARD", ArrowDown: "BACKWARD", ArrowLeft: "LEFT", ArrowRight: "RIGHT" };

addEventListener("keydown", event => {
    if (event.key === "Escape") return run($("estop"), emergencyStop);

    const move = KEYS[event.key];
    if (!move || !$("kontrol").classList.contains("show")) return;

    event.preventDefault();
    if (!event.repeat) pressMove(document.querySelector(`[data-move=${move}]`));
});

addEventListener("keyup", event => {
    if (held && KEYS[event.key] === held.dataset.move) releaseMove();
});

addEventListener("blur", () => releaseMove());
document.addEventListener("visibilitychange", () => releaseMove());

// ------------------------------------------------------------
// Setelan
// ------------------------------------------------------------

// Isian mengikuti robot, kecuali sedang diubah oleh pengguna.
const FIELDS = {
    kp: "Kp", ki: "Ki", kd: "Kd", sp: "Titik tegak", drv: "Maju/mundur", trn: "Belok"
};

for (const id in FIELDS)
    $(id).addEventListener("input", () => { $(id).dataset.edited = "1"; });

async function save(path, ...ids) {
    for (const id of ids) {
        const { value, min, max } = $(id);
        if (value === "" || Number(value) < Number(min) || Number(value) > Number(max))
            throw new Error(`${FIELDS[id]} harus ${min} sampai ${max}`);
    }

    const result = await call(path + "?" + ids.map(id => id + "=" + $(id).value).join("&"));

    for (const id of ids) {
        delete $(id).dataset.edited;
        data[id] = Number($(id).value);
    }

    return result;
}

onClick($("savePid"), () => save("/pid", "kp", "ki", "kd"));
onClick($("saveSp"), () => save("/config", "sp"));
onClick($("saveMove"), () => save("/config", "drv", "trn"));
onClick($("calibrate"), () => call("/calibrate"));

onClick($("level"), async () => {
    if (Math.abs(data.angle) > 10) throw new Error("Robot terlalu miring, maksimal 10 derajat");
    $("sp").value = data.angle.toFixed(2);
    await save("/config", "sp");
    return "Titik tegak disimpan: " + $("sp").value + " derajat";
});

all("[data-test]").forEach(b =>
    onClick(b, () => call(`/motortest?m=${b.dataset.test}&dir=${b.dataset.dir}`)));

all("[data-auto]").forEach(b => b.addEventListener("click", () => {
    if (b.dataset.auto === "reset" && !confirm("Hapus semua data belajar Auto-Tune?")) return;
    run(b, () => call("/autotune?action=" + b.dataset.auto));
}));

all("[data-inv]").forEach(box => box.addEventListener("change", async () => {
    const value = box.checked ? 1 : 0;
    box.dataset.running = "1";

    try {
        toast(await call(`/config?${box.dataset.inv}=${value}`));
        data[box.dataset.inv] = value;
    } catch (error) {
        toast(error.message, true);
    }

    delete box.dataset.running;
    render();
}));

// ------------------------------------------------------------
// Tampilan status
// ------------------------------------------------------------

const MOVES = { STOP: "Diam", FORWARD: "Maju", BACKWARD: "Mundur", LEFT: "Kiri", RIGHT: "Kanan" };

const ML_TEXT = {
    "NO DATA YET": "Belum ada data. Tekan ARM untuk percobaan pertama.",
    "LEARNING": "Sedang belajar. Ulangi ARM sampai PID stabil ditemukan.",
    "STABLE PID FOUND": "PID stabil ditemukan dan akan dipakai terus.",
    "CHECK MOTOR/IMU DIRECTION": "Robot jatuh sangat cepat 5 kali berturut-turut. Cek arah roda dan sensor di bagian 1, lalu hapus data belajar."
};

const degrees = value => value.toFixed(1) + "°";

function duration(ms) {
    const s = ms / 1000;
    return s < 60 ? s.toFixed(1) + " dtk"
                  : Math.floor(s / 60) + " mnt " + Math.floor(s % 60) + " dtk";
}

function clock(ms) {
    const s = Math.floor(ms / 1000);
    const two = n => String(n).padStart(2, "0");
    const hours = s >= 3600 ? Math.floor(s / 3600) + ":" : "";
    return hours + two(Math.floor(s / 60) % 60) + ":" + two(s % 60);
}

// rows: [nama, isi, baik?]
function fillList(id, rows) {
    $(id).replaceChildren(...rows.map(([name, value, good]) => {
        const li = document.createElement("li");
        const b = document.createElement("b");
        b.textContent = value;
        b.className = good ? "good" : "warn";
        li.append(name, b);
        return li;
    }));
}

function render() {
    const d = data;
    const armed = online && !!d.armed;
    const idle = online && !d.armed;
    const tilt = d ? Math.abs(d.angle - d.sp) : 0;
    const ready = idle && d.imu && d.cal && d.pwm && tilt <= 10;

    // Tombol
    enable($("arm"), ready);
    enable($("disarm"), armed);
    all("[data-move], #stop").forEach(b => enable(b, armed));
    all("[data-test], [data-auto], #calibrate, #level").forEach(b => enable(b, idle));
    all("#savePid, #saveSp, #saveMove").forEach(b => enable(b, online));
    all("[data-inv]").forEach(box => { box.disabled = !idle; });

    if (held && !armed) releaseMove();

    text("link", online ? "Terhubung" : d ? "Koneksi terputus" : "Menghubungkan...");
    $("link").className = d && !online ? "off" : "";

    text("armHint", !online ? "Menunggu koneksi ke robot..."
        : armed ? "Robot sedang menyeimbangkan diri. Pegang robot sebelum DISARM."
        : ready ? "Siap. Pegang robot tegak, lalu tekan ARM."
        : "Belum bisa ARM. Penuhi syarat yang berwarna merah.");

    text("moveHint", armed ? "Tekan dan tahan untuk bergerak. Lepas untuk berhenti."
                           : "Aktif setelah robot di-ARM.");

    text("sumMode", !online ? "?" : armed ? "AKTIF" : "MATI");
    text("sumAngle", online ? degrees(d.angle) : "?");
    text("sumMove", online ? MOVES[d.command] : "?");

    if (!d) return;

    fillList("ready", [
        ["Sensor IMU", d.imu ? "Siap" : "Terputus", d.imu],
        ["Kalibrasi gyro", d.cal ? "Siap" : "Belum, jangan sentuh robot", d.cal],
        ["Driver motor", d.pwm ? "Siap" : "Gagal", d.pwm],
        ["Posisi tegak", tilt <= 10 ? "Siap" : `Miring ${degrees(tilt)}, maksimal 10°`, tilt <= 10]
    ]);

    // Monitor
    text("rms", degrees(d.rms));
    text("gyro", d.gyro.toFixed(0) + "°/dtk");
    text("runLabel", armed ? "Lama berdiri sekarang" : "Lama berdiri terakhir");
    text("run", duration(d.run));
    text("best", duration(d.best));
    text("falls", d.falls);
    text("pid", d.pid);

    fillList("health", [
        ["Kecepatan kontrol", d.hz + " / 200 per dtk", d.hz >= 190],
        ["Jeda terlama", (d.maxus / 1000).toFixed(1) + " ms", d.maxus <= 10000],
        ["Sinyal WiFi", d.rssi + " dBm", d.rssi > -75],
        ["Memori bebas", Math.round(d.heap / 1024) + " KB", d.heap > 40960],
        ["Menyala selama", clock(d.up), true]
    ]);

    // Setelan
    text("gains", `Kp ${d.kp} / Ki ${d.ki} / Kd ${d.kd}`);
    text("mlText", d.auto ? ML_TEXT[d.ml] || d.ml
                          : "Mode manual. Robot tidak belajar dan memakai PID dari bagian 4.");
    text("tried", d.tried);
    text("bad", d.bad);

    all("[data-auto=on]")[0].setAttribute("aria-pressed", !!d.auto);
    all("[data-auto=off]")[0].setAttribute("aria-pressed", !d.auto);

    for (const id in FIELDS)
        if (!$(id).dataset.edited && document.activeElement !== $(id)) $(id).value = d[id];

    all("[data-inv]").forEach(box => {
        if (!box.dataset.running) box.checked = !!d[box.dataset.inv];
    });
}

// ------------------------------------------------------------
// Grafik
// ------------------------------------------------------------

// Isi sampel: [waktu ms, sudut, target, gyro, kiri, kanan]
const KEEP = 12000;   // 10 menit
let buffer = [];
let frozen = null;    // salinan data saat dijeda
let range = 30;       // detik
let hoverX = null;    // posisi penunjuk, 0 sampai 1

function drawChart(canvas, series, fixedPeak) {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width) return;

    const ratio = devicePixelRatio || 1;
    canvas.width = width * ratio;
    canvas.height = height * ratio;

    const ctx = canvas.getContext("2d");
    ctx.scale(ratio, ratio);
    ctx.font = "12px Arial";

    const source = frozen || buffer;
    const left = 36, right = width - 6, top = 8, bottom = height - 22;

    if (!source.length) {
        ctx.fillStyle = "#5c5c5c";
        ctx.fillText("Menunggu data...", left, height / 2);
        return;
    }

    const end = source[source.length - 1][0];
    const start = end - range * 1000;
    const view = source.filter(s => s[0] >= start);

    // Skala naik otomatis kelipatan 10, kecuali sudah ditentukan.
    let peak = 10;
    for (const s of view)
        for (const line of series) peak = Math.max(peak, Math.abs(s[line.index]));
    peak = fixedPeak || Math.ceil(peak / 10) * 10;

    const x = t => left + (t - start) / (end - start) * (right - left);
    const y = v => (top + bottom) / 2 - v / peak * (bottom - top) / 2;

    // Garis bantu
    ctx.lineWidth = 1;
    ctx.textAlign = "right";
    ctx.fillStyle = "#5c5c5c";

    for (const v of [peak, peak / 2, 0, -peak / 2, -peak]) {
        ctx.strokeStyle = v === 0 ? "#aaa" : "#e6e6e6";
        ctx.beginPath();
        ctx.moveTo(left, y(v));
        ctx.lineTo(right, y(v));
        ctx.stroke();
        ctx.fillText(Math.round(v), left - 6, y(v) + 4);
    }

    ctx.fillText(frozen ? "dijeda" : "sekarang", right, height - 4);
    ctx.textAlign = "left";
    ctx.fillText(`-${range} dtk`, left, height - 4);

    // Data
    ctx.lineJoin = "round";

    for (const line of [...series].reverse()) {
        ctx.strokeStyle = line.dash ? "#777" : "#222";
        ctx.lineWidth = line.dash ? 1.5 : 2;
        ctx.setLineDash(line.dash ? [5, 4] : []);
        ctx.beginPath();

        let previous = -1e9;

        for (const s of view) {
            // Putus garis jika ada data yang hilang.
            if (s[0] - previous > 1000) ctx.moveTo(x(s[0]), y(s[line.index]));
            else ctx.lineTo(x(s[0]), y(s[line.index]));
            previous = s[0];
        }

        ctx.stroke();
    }

    // Penunjuk: geser jari atau mouse untuk melihat nilai.
    let picked = view[view.length - 1];

    if (hoverX !== null) {
        const t = start + (hoverX * width - left) / (right - left) * (end - start);

        picked = view.reduce((a, b) => Math.abs(b[0] - t) < Math.abs(a[0] - t) ? b : a);

        ctx.setLineDash([]);
        ctx.strokeStyle = "#222";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(x(picked[0]), top);
        ctx.lineTo(x(picked[0]), bottom);
        ctx.stroke();
    }

    for (const line of series)
        text(line.label, picked[line.index].toFixed(line.digits) + line.unit);
}

function drawCharts() {
    drawChart($("chartAngle"), [
        { index: 1, label: "lgAngle", digits: 1, unit: "°" },
        { index: 2, label: "lgTarget", digits: 1, unit: "°", dash: true }
    ]);

    drawChart($("chartMotor"), [
        { index: 4, label: "lgLeft", digits: 0, unit: "" },
        { index: 5, label: "lgRight", digits: 0, unit: "", dash: true }
    ], 255);
}

all("canvas").forEach(canvas => {
    canvas.addEventListener("pointermove", event => {
        hoverX = event.offsetX / canvas.clientWidth;
        drawCharts();
    });

    for (const name of ["pointerleave", "pointercancel"])
        canvas.addEventListener(name, () => { hoverX = null; drawCharts(); });
});

addEventListener("resize", drawCharts);

function setRange(seconds) {
    range = seconds;
    all("[data-range]").forEach(b => b.setAttribute("aria-pressed", Number(b.dataset.range) === range));
    drawCharts();
}

all("[data-range]").forEach(b => b.addEventListener("click", () => setRange(Number(b.dataset.range))));

$("pause").addEventListener("click", () => {
    frozen = frozen ? null : buffer.slice();
    text("pause", frozen ? "Lanjutkan grafik" : "Jeda grafik");
    $("pause").setAttribute("aria-pressed", !!frozen);
    drawCharts();
});

onClick($("csv"), async () => {
    if (!buffer.length) throw new Error("Belum ada data");

    const rows = ["waktu_ms,sudut,target,gyro,pwm_kiri,pwm_kanan", ...buffer.map(s => s.join(","))];
    const link = document.createElement("a");
    link.href = URL.createObjectURL(new Blob([rows.join("\n")], { type: "text/csv" }));
    link.download = "data_robot.csv";
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    return buffer.length + " baris data diunduh";
});

// ------------------------------------------------------------
// Pembaruan data
// ------------------------------------------------------------

let lastSample = 0, lastEvent = 0, failures = 0;

function addEvents(list) {
    for (const [seq, ms, message] of list) {
        const li = document.createElement("li");
        const time = document.createElement("time");
        time.textContent = clock(ms);
        li.append(time, message);
        $("log").prepend(li);
        lastEvent = seq;
    }

    while ($("log").children.length > 100) $("log").lastChild.remove();
}

async function update() {
    let fresh;

    try {
        fresh = JSON.parse(await call(`/status?since=${lastSample}&ev=${lastEvent}`));
    } catch (error) {
        if (++failures >= 2) online = false;
        return;
    }

    failures = 0;

    // Robot menyala ulang: buang data lama, ambil lagi dari awal.
    if (data && fresh.up < data.up) {
        buffer = [];
        $("log").replaceChildren();
        lastSample = lastEvent = 0;
        data = null;
        online = false;
        return;
    }

    // Beri tahu jika motor mati sendiri.
    if (data && data.armed && !fresh.armed)
        for (const [, , message] of fresh.e)
            if (message.startsWith("Robot jatuh") || message.startsWith("IMU")) toast(message, true);

    data = fresh;
    online = true;
    lastSample = fresh.seq;

    buffer.push(...fresh.s);
    if (buffer.length > KEEP) buffer.splice(0, buffer.length - KEEP);

    addEvents(fresh.e);
}

async function loop() {
    for (;;) {
        await update();
        render();
        if (!frozen) drawCharts();
        await sleep(300);
    }
}

setRange(30);
showTab(location.hash.slice(1));
render();
loop();
</script>

</body>
</html>
)rawliteral";
