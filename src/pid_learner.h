#pragma once

// ============================================================
// PID LEARNER - penyetel PID otomatis
//
// 1. FuzzyGain  : saat robot berjalan, menguatkan / melemahkan
//                 Kp dan Kd sesuai kemiringan (200 kali/detik).
// 2. PidLearner : belajar dari setiap percobaan (ARM sampai
//                 jatuh / DISARM). PID yang membuat robot jatuh
//                 ditandai, lalu daerah di sekitarnya dihindari.
//
// File ini tidak memakai fungsi Arduino, jadi bisa diuji di PC.
// ============================================================

#include <math.h>
#include <stdint.h>

struct PidGains
{
    float kp, ki, kd;
};

// ------------------------------------------------------------
// FUZZY LOGIC
// ------------------------------------------------------------

struct FuzzyScale
{
    float kp, kd;
};

inline float fuzzyRamp(float x, float low, float high)
{
    float y = (x - low) / (high - low);
    return y < 0.0f ? 0.0f : (y > 1.0f ? 1.0f : y);
}

// angleError = sudut - target (derajat), rate = gyro (derajat/detik)
inline FuzzyScale fuzzyGain(float angleError, float rate)
{
    float e = fabsf(angleError);

    // Positif = semakin jatuh, negatif = sedang kembali tegak.
    float falling = angleError >= 0.0f ? rate : -rate;

    // Di dekat tegak, arah jatuh belum berarti: cegah lompatan.
    falling *= fuzzyRamp(e, 0.0f, 1.5f);

    float eLarge = fuzzyRamp(e, 6.0f, 12.0f);
    float eSmall = 1.0f - fuzzyRamp(e, 2.0f, 6.0f);
    float eMed = 1.0f - eLarge - eSmall;

    float rFall = fuzzyRamp(falling, 20.0f, 80.0f);
    float rReturn = fuzzyRamp(-falling, 20.0f, 80.0f);
    float rStill = 1.0f - rFall - rReturn;

    const float errorSet[3] = {eSmall, eMed, eLarge};
    const float rateSet[3] = {rReturn, rStill, rFall};

    // Aturan fuzzy. Kolom: kembali tegak | diam | semakin jatuh
    static const float KP_RULE[3][3] = {
        {0.95f, 0.90f, 1.00f},  // miring kecil
        {0.90f, 1.05f, 1.15f},  // miring sedang
        {1.00f, 1.20f, 1.30f}}; // miring besar

    static const float KD_RULE[3][3] = {
        {1.10f, 0.95f, 1.15f},
        {1.15f, 1.00f, 1.10f},
        {1.15f, 1.00f, 1.10f}};

    FuzzyScale out = {0.0f, 0.0f};

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            float w = errorSet[i] * rateSet[j];
            out.kp += w * KP_RULE[i][j];
            out.kd += w * KD_RULE[i][j];
        }
    }

    return out;
}

// ------------------------------------------------------------
// PEMBELAJARAN DARI PERCOBAAN
// ------------------------------------------------------------

class PidLearner
{
public:
    static constexpr int MAX_RECORDS = 48;

    // Batas pencarian PID.
    static constexpr float KP_MIN = 6.0f, KP_MAX = 45.0f;
    static constexpr float KI_MIN = 0.0f, KI_MAX = 200.0f;
    static constexpr float KD_MIN = 0.1f, KD_MAX = 2.5f;

    // Percobaan tanpa jatuh yang lebih singkat dari ini diabaikan.
    static constexpr float MIN_SUCCESS_TIME = 10.0f;

    // Skor sebaik ini = berhenti mencari, pakai terus.
    static constexpr float GOOD_SCORE = 0.70f;

    struct Record
    {
        PidGains gains;
        float score; // rata-rata, 0 (buruk) sampai 1 (sempurna)
        uint16_t falls;
        uint16_t successes;
    };

    // Data yang disimpan ke flash.
    struct Memory
    {
        uint32_t magic;
        int32_t count;
        int32_t quickFalls; // jatuh < 1 detik berturut-turut
        Record records[MAX_RECORDS];
    };

    static constexpr uint32_t MAGIC = 0x50494431; // "PID1"

    Memory mem;

    explicit PidLearner(uint32_t seed = 1) { clear(); setSeed(seed); }

    void setSeed(uint32_t seed) { rng = seed ? seed : 1; }

    void clear()
    {
        mem = Memory();
        mem.magic = MAGIC;
        running = false;
    }

    bool memoryValid() const
    {
        if (mem.magic != MAGIC || mem.count < 0 || mem.count > MAX_RECORDS)
            return false;

        for (int i = 0; i < mem.count; i++)
        {
            const Record &r = mem.records[i];

            if (!isfinite(r.score) || !inRange(r.gains))
                return false;
        }

        return true;
    }

    // ---- Siklus percobaan ----

    void begin(const PidGains &g)
    {
        current = g;
        elapsed = sumError2 = sumRate2 = 0.0f;
        running = true;
    }

    void sample(float angleError, float rate, float dt)
    {
        if (!running)
            return;

        elapsed += dt;
        sumError2 += angleError * angleError * dt;
        sumRate2 += rate * rate * dt;
    }

    void abort() { running = false; }

    // Mengembalikan true jika ada hal baru yang dipelajari.
    bool finish(bool fell)
    {
        if (!running)
            return false;

        running = false;

        if (!fell && elapsed < MIN_SUCCESS_TIME)
            return false;

        float score;

        if (fell)
        {
            // 0.0 sampai 0.5: makin lama bertahan makin baik.
            score = 0.5f * elapsed / (elapsed + 10.0f);
        }
        else
        {
            // 0.5 sampai 1.0: makin tenang makin baik.
            float rmsError = sqrtf(sumError2 / elapsed);
            float rmsRate = sqrtf(sumRate2 / elapsed);

            score = 0.5f + 0.5f * expf(-(rmsError / 6.0f + rmsRate / 150.0f));
        }

        mem.quickFalls = (fell && elapsed < 1.0f) ? mem.quickFalls + 1 : 0;

        addRecord(score, fell);
        return true;
    }

    // ---- Memilih PID untuk percobaan berikutnya ----

    PidGains propose(const PidGains &fallback)
    {
        if (mem.count == 0)
            return clampGains(fallback);

        int best = bestIndex();

        if (best >= 0 && isGood(mem.records[best]))
            return mem.records[best].gains;

        Point center = toPoint(
            best >= 0 ? mem.records[best].gains : clampGains(fallback));

        // Nilai 300 kandidat, ambil yang paling menjanjikan.
        Point chosen = center;
        float chosenValue = -1e9f;

        for (int i = 0; i < 300; i++)
        {
            Point p;

            for (int k = 0; k < 3; k++)
            {
                // Separuh di sekitar yang terbaik, separuh acak.
                p.x[k] = (i & 1)
                             ? random01()
                             : center.x[k] + 0.45f * (random01() + random01() - 1.0f);

                p.x[k] = p.x[k] < 0.0f ? 0.0f : (p.x[k] > 1.0f ? 1.0f : p.x[k]);
            }

            float value = evaluate(p);

            if (value > chosenValue)
            {
                chosenValue = value;
                chosen = p;
            }
        }

        return toGains(chosen);
    }

    // ---- Informasi untuk dashboard ----

    int bestIndex() const
    {
        int best = -1;

        for (int i = 0; i < mem.count; i++)
        {
            if (isBad(mem.records[i]))
                continue;

            if (best < 0 || mem.records[i].score > mem.records[best].score)
                best = i;
        }

        return best;
    }

    int badCount() const
    {
        int n = 0;

        for (int i = 0; i < mem.count; i++)
            n += isBad(mem.records[i]) ? 1 : 0;

        return n;
    }

    const char *status() const
    {
        if (mem.quickFalls >= 5)
            return "CHECK MOTOR/IMU DIRECTION";

        if (mem.count == 0)
            return "NO DATA YET";

        int best = bestIndex();

        return best >= 0 && isGood(mem.records[best]) ? "STABLE PID FOUND"
                                                       : "LEARNING";
    }

private:
    struct Point
    {
        float x[3]; // Kp, Ki, Kd dalam skala 0..1
    };

    PidGains current = {0, 0, 0};
    float elapsed = 0.0f, sumError2 = 0.0f, sumRate2 = 0.0f;
    bool running = false;
    uint32_t rng = 1;

    // PID buruk: lebih sering jatuh daripada berhasil.
    static bool isBad(const Record &r) { return r.falls > r.successes; }

    static bool isGood(const Record &r)
    {
        return !isBad(r) && r.score >= GOOD_SCORE;
    }

    static bool inRange(const PidGains &g)
    {
        // Perbandingan dengan NaN selalu false.
        return g.kp >= 0.0f && g.kp <= 100.0f &&
               g.ki >= 0.0f && g.ki <= 300.0f &&
               g.kd >= 0.0f && g.kd <= 50.0f;
    }

    static float clampf(float v, float lo, float hi)
    {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    static PidGains clampGains(const PidGains &g)
    {
        return {clampf(g.kp, KP_MIN, KP_MAX),
                clampf(g.ki, KI_MIN, KI_MAX),
                clampf(g.kd, KD_MIN, KD_MAX)};
    }

    static Point toPoint(const PidGains &g)
    {
        return {{(g.kp - KP_MIN) / (KP_MAX - KP_MIN),
                 (g.ki - KI_MIN) / (KI_MAX - KI_MIN),
                 (g.kd - KD_MIN) / (KD_MAX - KD_MIN)}};
    }

    static PidGains toGains(const Point &p)
    {
        return {KP_MIN + p.x[0] * (KP_MAX - KP_MIN),
                KI_MIN + p.x[1] * (KI_MAX - KI_MIN),
                KD_MIN + p.x[2] * (KD_MAX - KD_MIN)};
    }

    float random01() // xorshift32
    {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return (rng >> 8) / 16777216.0f;
    }

    // Perkiraan skor dari percobaan terdekat + bonus daerah baru.
    float evaluate(const Point &p) const
    {
        constexpr float WIDTH = 0.18f;       // jangkauan pengaruh
        constexpr float AVOID_RADIUS = 0.10f; // daerah terlarang

        float weightSum = 0.3f;
        float scoreSum = 0.3f * 0.3f; // dugaan awal: skor 0.3
        float penalty = 0.0f;

        for (int i = 0; i < mem.count; i++)
        {
            Point q = toPoint(mem.records[i].gains);
            float d2 = 0.0f;

            for (int k = 0; k < 3; k++)
                d2 += (p.x[k] - q.x[k]) * (p.x[k] - q.x[k]);

            if (isBad(mem.records[i]) && d2 < AVOID_RADIUS * AVOID_RADIUS)
                penalty += 1.0f;

            float w = expf(-d2 / (2.0f * WIDTH * WIDTH));
            weightSum += w;
            scoreSum += w * mem.records[i].score;
        }

        return scoreSum / weightSum + 0.2f / sqrtf(1.0f + weightSum) - penalty;
    }

    void addRecord(float score, bool fell)
    {
        // PID yang sama persis: gabungkan hasilnya.
        for (int i = 0; i < mem.count; i++)
        {
            Record &r = mem.records[i];

            if (fabsf(r.gains.kp - current.kp) < 0.01f &&
                fabsf(r.gains.ki - current.ki) < 0.01f &&
                fabsf(r.gains.kd - current.kd) < 0.01f)
            {
                // Bobot dibatasi 4 agar tetap bisa beradaptasi.
                int n = r.falls + r.successes;
                n = n > 4 ? 4 : n;

                r.score = (r.score * n + score) / (n + 1);

                // Hitungan lama ikut dilupakan perlahan.
                if (r.falls + r.successes >= 8)
                {
                    r.falls /= 2;
                    r.successes /= 2;
                }

                (fell ? r.falls : r.successes)++;
                return;
            }
        }

        if (mem.count == MAX_RECORDS)
        {
            // Penuh: buang yang tertua, kecuali yang terbaik.
            int drop = bestIndex() == 0 ? 1 : 0;

            for (int i = drop; i < MAX_RECORDS - 1; i++)
                mem.records[i] = mem.records[i + 1];

            mem.count--;
        }

        Record r = {current, score,
                    (uint16_t)(fell ? 1 : 0), (uint16_t)(fell ? 0 : 1)};

        mem.records[mem.count++] = r;
    }
};
