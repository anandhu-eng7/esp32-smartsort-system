#include "Arduino.h"

// ============================================================================
// STUDENT CONFIGURATION
// Replace 0 with your student number (numeric digits only)
// Example: For UP1234567, enter 1234567
// ============================================================================
#define STUDENT_NUMBER 2551569

// ============================================================================
// SYSTEM PARAMETERS - AUTO-GENERATED FROM STUDENT_NUMBER
// DO NOT MODIFY MANUALLY - Computed by generateParameters()
// ============================================================================
struct SystemParams {
    float v1, v2, v3;                  // Conveyor speeds (cm/s)
    float d0, d1, d2, d3, d4;          // Conv1 distances from obstruction sensor (cm)
    float d5, d6;                      // Conv2/Conv3 total lengths (cm)
    float L_min, L_max, L_threshold;   // Length criteria (cm)
    float W_min, W_max, W_threshold;   // Weight criteria (g)
    float T_gate;                      // Gate mechanical response time (ms)
    int C1, C2, C3;                    // Area capacities (products)
    int productInterval;               // Product loading interval (ms)
};

SystemParams sp;

#define DIST_LEAD   10.0f   // Fixed: entry point to obstruction sensor (cm)
#define DEBUG_PIN   12

// ============================================================================
// TYPE DEFINITIONS
// ============================================================================
enum class ProductEventType {
    OBSTRUCTION_SENSOR_RISE,
    OBSTRUCTION_SENSOR_FALL,
    G2_CHECK,                       // Size gate check
    WEIGHT_SENSOR_ENTER_WINDOW,
    WEIGHT_SENSOR_EXIT_WINDOW,
    G3_CHECK,                       // Weight gate check
    BARCODE_SENSOR_ENTER_WINDOW,
    BARCODE_SENSOR_EXIT_WINDOW,
    G4_CHECK,                       // Routing gate check
    ARRIVE_DESTINATION,             // Product reaches final area
    FINISH
};

struct Product {
    float length;       // Product length (cm)
    float weight;       // Product weight (g)
    int   barcodeID;    // Barcode tracking number
};

struct ProductEvent {
    uint64_t         triggerTimeMicros;
    ProductEventType eventType;
    int              gateExpected;       // For gate checks: expected gate state (0 or 1)
    int              destArea;           // For ARRIVE: destination area (0=A1, 1=A2, 2=A3)
};

struct ProductScheduler {
    Product product;
    ProductEvent events[16];
    int totalEvents;
    int currentEventIndex;
    int debugPin;
    hw_timer_t* timerHandle;
};

// Gate error counters: [0]=G2, [1]=G3, [2]=G4
// Check these to verify your gate control is correct (should all be 0)
volatile int errorGateCNT[3] = {0};

// Ground truth area counts (maintained by simulator)
volatile int simAreaCount[3] = {0, 0, 0};  // Area1, Area2, Area3

extern void startSimulator(void);

// ============================================================================
// PARAMETER GENERATION (deterministic from student number)
// ============================================================================
static uint32_t paramHash(uint32_t seed, uint32_t idx) {
    uint32_t v = seed * 2654435761u + idx * 2246822519u;
    v ^= v >> 16;
    v *= 0x45d9f3bu;
    v ^= v >> 16;
    return v;
}

static float paramRangeF(uint32_t seed, uint32_t idx, float lo, float hi) {
    return lo + (float)(paramHash(seed, idx) % 10001u) / 10000.0f * (hi - lo);
}

static int paramRangeI(uint32_t seed, uint32_t idx, int lo, int hi) {
    return lo + (int)(paramHash(seed, idx) % (uint32_t)(hi - lo + 1));
}

void generateParameters(uint32_t sn) {
    if (sn == 0) {
        // Default parameters (no student number set)
        sp.v1 = 100.0f;  sp.v2 = 120.0f;  sp.v3 = 80.0f;
        sp.d0 = 15.0f;   sp.d1 = 25.0f;   sp.d2 = 35.0f;
        sp.d3 = 45.0f;   sp.d4 = 55.0f;
        sp.d5 = 40.0f;   sp.d6 = 40.0f;
        sp.L_min = 4.5f;  sp.L_max = 5.5f;  sp.L_threshold = 5.0f;
        sp.W_min = 90.0f;  sp.W_max = 110.0f;  sp.W_threshold = 100.0f;
        sp.T_gate = 3.0f;
        sp.C1 = 5;  sp.C2 = 10;  sp.C3 = 10;
        sp.productInterval = 500;
        return;
    }

    sp.v1 = paramRangeF(sn, 1, 80.0f, 120.0f);
    sp.v2 = paramRangeF(sn, 2, 100.0f, 150.0f);
    sp.v3 = paramRangeF(sn, 3, 60.0f, 100.0f);

    sp.d0 = paramRangeF(sn, 4, 12.0f, 20.0f);
    sp.d1 = sp.d0 + paramRangeF(sn, 5, 8.0f, 15.0f);
    sp.d2 = sp.d1 + paramRangeF(sn, 6, 8.0f, 15.0f);
    sp.d3 = sp.d2 + paramRangeF(sn, 7, 8.0f, 15.0f);
    sp.d4 = sp.d3 + paramRangeF(sn, 8, 8.0f, 15.0f);
    sp.d5 = paramRangeF(sn, 9, 30.0f, 50.0f);
    sp.d6 = paramRangeF(sn, 10, 30.0f, 50.0f);

    sp.L_min = paramRangeF(sn, 11, 4.0f, 5.0f);
    sp.L_max = sp.L_min + paramRangeF(sn, 12, 0.8f, 1.5f);
    sp.L_threshold = (sp.L_min + sp.L_max) / 2.0f;

    sp.W_min = paramRangeF(sn, 13, 80.0f, 100.0f);
    sp.W_max = sp.W_min + paramRangeF(sn, 14, 15.0f, 30.0f);
    sp.W_threshold = (sp.W_min + sp.W_max) / 2.0f;

    sp.T_gate = paramRangeF(sn, 15, 2.0f, 5.0f);

    sp.C1 = paramRangeI(sn, 16, 3, 8);
    sp.C2 = paramRangeI(sn, 17, 8, 15);
    sp.C3 = paramRangeI(sn, 18, 8, 15);

    sp.productInterval = paramRangeI(sn, 19, 400, 600);
}

void printParameters() {
    Serial.println("========== SmartSort System Parameters ==========");
    Serial.printf("Student Number: %u\n", (unsigned)STUDENT_NUMBER);
    Serial.println("----- Conveyor Speeds -----");
    Serial.printf("  v1 (Conv1): %.1f cm/s\n", sp.v1);
    Serial.printf("  v2 (Conv2): %.1f cm/s\n", sp.v2);
    Serial.printf("  v3 (Conv3): %.1f cm/s\n", sp.v3);
    Serial.println("----- Distances (from obstruction sensor, cm) -----");
    Serial.printf("  d0 (to G2):      %.1f\n", sp.d0);
    Serial.printf("  d1 (to Weight):  %.1f\n", sp.d1);
    Serial.printf("  d2 (to G3):      %.1f\n", sp.d2);
    Serial.printf("  d3 (to Barcode): %.1f\n", sp.d3);
    Serial.printf("  d4 (to G4):      %.1f\n", sp.d4);
    Serial.printf("  d5 (Conv2 len):  %.1f\n", sp.d5);
    Serial.printf("  d6 (Conv3 len):  %.1f\n", sp.d6);
    Serial.println("----- Length Criteria (cm) -----");
    Serial.printf("  L_min=%.2f  L_max=%.2f  L_threshold=%.2f\n", sp.L_min, sp.L_max, sp.L_threshold);
    Serial.println("----- Weight Criteria (g) -----");
    Serial.printf("  W_min=%.2f  W_max=%.2f  W_threshold=%.2f\n", sp.W_min, sp.W_max, sp.W_threshold);
    Serial.println("----- Timing & Capacity -----");
    Serial.printf("  T_gate=%.1f ms  Interval=%d ms\n", sp.T_gate, sp.productInterval);
    Serial.printf("  C1=%d  C2=%d  C3=%d\n", sp.C1, sp.C2, sp.C3);
    Serial.println("=================================================");
}

// ============================================================================
// PRODUCT ARRAY - Generated based on parameters to cover all sorting paths
// Students may modify this array for additional testing
// ============================================================================
#define MAX_TEST_PRODUCTS 20
Product productArray[MAX_TEST_PRODUCTS];
int numProducts = 0;

void generateProductArray() {
    int idx = 0;
    float Lmid = (sp.L_min + sp.L_max) / 2.0f;
    float Wmid = (sp.W_min + sp.W_max) / 2.0f;

    // Category 1: Size abnormal (too short) -> Area 1 via G2
    productArray[idx++] = {sp.L_min - 0.5f, Wmid, 1001};
    productArray[idx++] = {sp.L_min - 1.0f, Wmid + 3.0f, 1002};

    // Category 2: Size abnormal (too long) -> Area 1 via G2
    productArray[idx++] = {sp.L_max + 0.5f, Wmid, 1003};
    productArray[idx++] = {sp.L_max + 0.8f, Wmid - 2.0f, 1004};

    // Category 3: Normal size, weight too light -> Area 1 via G3
    productArray[idx++] = {Lmid, sp.W_min - 5.0f, 1005};
    productArray[idx++] = {sp.L_min + 0.1f, sp.W_min - 3.0f, 1006};

    // Category 4: Normal size, weight too heavy -> Area 1 via G3
    productArray[idx++] = {Lmid, sp.W_max + 5.0f, 1007};
    productArray[idx++] = {sp.L_max - 0.1f, sp.W_max + 3.0f, 1008};

    // Category 5: Normal, small & light -> Area 2 (L<=Lthresh AND W<=Wthresh)
    productArray[idx++] = {sp.L_min + 0.1f, sp.W_min + 1.0f, 1009};
    productArray[idx++] = {sp.L_threshold, sp.W_threshold, 1010};       // Edge case: exactly at threshold
    productArray[idx++] = {sp.L_threshold - 0.1f, sp.W_threshold - 1.0f, 1011};

    // Category 6: Normal, large or heavy -> Area 3
    productArray[idx++] = {sp.L_threshold + 0.1f, sp.W_threshold - 1.0f, 1012};
    productArray[idx++] = {sp.L_min + 0.2f, sp.W_threshold + 1.0f, 1013};
    productArray[idx++] = {sp.L_max - 0.1f, sp.W_max - 1.0f, 1014};
    productArray[idx++] = {sp.L_threshold + 0.2f, sp.W_threshold + 2.0f, 1015};

    // Edge cases
    productArray[idx++] = {sp.L_min, sp.W_min, 1016};    // Exactly at min boundaries -> Area 2
    productArray[idx++] = {sp.L_max, sp.W_max, 1017};    // Exactly at max -> Area 3
    productArray[idx++] = {Lmid, Wmid, 1018};             // Center values -> Area 2

    numProducts = idx;
}

/*!!!!!!!!!!!!!!!!!!ANY CODE ABOVE THIS LINE SHOULD NOT BE MODIFIED BY STUDENTS!!!!!!!!!!!!!!!!!!!*/
/*=========================== INTERFACE BETWEEN SIMULATOR AND STUDENT CODE ============================*/

/*
 * g_obstructionSensorPin outputs the physical signal of the obstruction sensor (for oscilloscope).
 */
#define g_obstructionSensorPin    32

/*
 * Debug output pins for gate signals (for oscilloscope verification).
 * The simulator does NOT read these - they are for your debugging only.
 */
#define gate2DebugPin             33
#define gate3DebugPin             27
#define gate4DebugPin             14

/*
 * SHARED VARIABLES - DO NOT RENAME
 * The simulator uses these to provide sensor data and check your gate controls.
 */
// ========== Simulator writes, students read ==========
volatile bool   g_obstructionSensor = false;  // Obstruction sensor state
volatile int    g_barcodeReader     = 0;       // Barcode reading (0=invalid/not in window)
volatile float  g_weightSensor      = 0.0f;    // Weight reading (0=invalid/not in window)

// ========== Students write, simulator reads ==========
// G1 (Intake): true=allow products in, false=block entry
volatile bool   g_gate1Ctrl = true;
// G2 (Size divert): false=let pass, true=activate pusher (divert to Area 1)
volatile bool   g_gate2Ctrl = false;
// G3 (Weight divert): false=let pass, true=activate pusher (divert to Area 1)
volatile bool   g_gate3Ctrl = false;
// G4 (Routing): false=route to Conv2/Area2, true=route to Conv3/Area3
volatile bool   g_gate4Ctrl = false;

/*================================= IMPLEMENT YOUR RTOS CODE BELOW ===================================*/
// ============================================================================
// ADDITIONAL TYPE DEFINITIONS
// ============================================================================

/* Timestamp pair from the obstruction sensor ISR */
typedef struct {
    int64_t riseEdgeUs;
    int64_t fallEdgeUs;
} product_timestamp_t;

/* Full product record stored in the status log */
typedef struct {
    float measuredLength;   // cm
    float measuredWeight;   // g  (0.0 if diverted before weighing sensor)
    int   barcodeID;        // 0 = not scanned / scan failed
    int   destArea;         // 1=Area1, 2=Area2, 3=Area3
} product_data_t;

// ============================================================================
// CONSTANTS
// ============================================================================
#define STATUS_LOG_SIZE  16   // circular log — last N products printed in sortRT

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

/* ISR → productProcessingTask */
static QueueHandle_t     g_edgeQueue = NULL;
static SemaphoreHandle_t g_mutex     = NULL;    // protects log & statistics

/* ISR scratch space */
static volatile product_timestamp_t g_currentTs = {0, 0};

/* Circular product log (oldest → newest) */
static product_data_t g_statusLog[STATUS_LOG_SIZE];
static int            g_logNext  = 0;   // next write slot (0..STATUS_LOG_SIZE-1)
static int            g_logTotal = 0;   // total ever written (unbounded counter)

/* Statistics — protected by g_mutex */
static float g_sumL  = 0.0f, g_sumW  = 0.0f; static int g_cntAll = 0;
static float g_sumL2 = 0.0f, g_sumW2 = 0.0f; static int g_cntA2  = 0;
static float g_sumL3 = 0.0f, g_sumW3 = 0.0f; static int g_cntA3  = 0;

/* System-wide emergency flag */
static volatile bool g_emergency = false;

// ============================================================================
// OBSTRUCTION SENSOR ISR
// Called by simulator on both rising and falling edges.
// Runs in hardware-timer ISR context — ISR-safe functions only.
// ============================================================================
void IRAM_ATTR obstructionSensorInterrupt() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (g_obstructionSensor) {
        /* Rising edge: front of product has reached the obstruction sensor */
        g_currentTs.riseEdgeUs = esp_timer_get_time();
    } else {
        /* Falling edge: back of product has just cleared the sensor.
           Post the complete timestamp pair to the processing task queue. */
        g_currentTs.fallEdgeUs = esp_timer_get_time();
        xQueueSendFromISR(g_edgeQueue, (const void *)&g_currentTs,
                          &xHigherPriorityTaskWoken);
        if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
    }
}

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

/*
 * waitUntilUs – block the calling task until wall-clock reaches targetUs.
 * Uses vTaskDelay for the coarse portion so the scheduler can run other
 * tasks, then busy-waits only for the sub-tick residual.
 */
static void waitUntilUs(int64_t targetUs) {
    int64_t now = esp_timer_get_time();
    if (targetUs <= now) return;                        // already past target

    int64_t   remainMs = (targetUs - now) / 1000LL;
    TickType_t ticks   = (TickType_t)(remainMs / portTICK_PERIOD_MS);
    if (ticks > 0) vTaskDelay(ticks);                  // coarse yield

    while (esp_timer_get_time() < targetUs) {}          // fine busy-wait
}

/* setGate – write a gate control variable and mirror state on debug GPIO */
static inline void setGate(volatile bool *ctrl, int debugPin, bool state) {
    *ctrl = state;
    digitalWrite(debugPin, state ? HIGH : LOW);
}

/* appendLog – add a product record to the circular log (call with g_mutex held) */
static void appendLog(float L, float W, int bc, int dest) {
    g_statusLog[g_logNext].measuredLength = L;
    g_statusLog[g_logNext].measuredWeight = W;
    g_statusLog[g_logNext].barcodeID      = bc;
    g_statusLog[g_logNext].destArea       = dest;
    g_logNext  = (g_logNext + 1) % STATUS_LOG_SIZE;
    g_logTotal++;
}

// ============================================================================
// PRODUCT PROCESSING TASK  (pinned to Core 0, priority 10)
//
// Design rationale
// ----------------
// Products arrive every ~productInterval ms but each product takes a similar
// duration to process, so timestamps queue up briefly.  All gate-assertion
// times are calculated from the absolute ISR fall-edge timestamp, NOT from
// the moment the task wakes up.  Therefore, even if the task is delayed by
// queue depth, waitUntilUs() still hits the correct wall-clock moment and
// gates are asserted on time.
//
// Timing derivation (all distances measured from obstruction sensor):
//   At the fall edge the product FRONT is at position L (cm past sensor).
//   Time from fall edge until front reaches position X:
//       t = (X - L) / v1   seconds
//   Gate must be asserted T_gate ms BEFORE front arrives:
//       assertTime = fallEdgeUs + ((X - L)/v1 * 1000 - T_gate) * 1000  [µs]
//   Weight / barcode sensor reads at centre of product:
//       centreTime = fallEdgeUs + (X - L/2) / v1 * 1e6               [µs]
// ============================================================================
void productProcessingTask(void *pvParameters) {
    product_timestamp_t ts;

    while (true) {

        /* ── 0. Wait for next product ─────────────────────────────────── */
        if (xQueueReceive(g_edgeQueue, &ts, portMAX_DELAY) != pdTRUE) continue;
        if (g_emergency) continue;

        /* ── 1. Measure length ────────────────────────────────────────── */
        /*  length = sensor-blocking duration × belt speed                 */
        float L  = (float)(ts.fallEdgeUs - ts.riseEdgeUs) * sp.v1 / 1.0e6f;
        float W  = 0.0f;   // filled at weight sensor (0 if diverted first)
        int   BC = 0;       // filled at barcode scanner (0 if not reached)

        /* ── 2. Gate G2 — size check ──────────────────────────────────── */
        /*
         * G2 position: d0 cm from sensor.
         * Assert gate T_gate ms before product front arrives.
         * G2 = true  → divert to Area 1  (size abnormal)
         * G2 = false → let product pass  (size OK)
         */
        bool sizeOk = (L >= sp.L_min - 0.05f && L <= sp.L_max + 0.05f);

        int64_t g2AssertUs = ts.fallEdgeUs +
            (int64_t)(((sp.d0 - L) / sp.v1 * 1000.0f - sp.T_gate * 2.5f) * 1000.0f);
        waitUntilUs(g2AssertUs);
        setGate(&g_gate2Ctrl, gate2DebugPin, !sizeOk);

        if (!sizeOk) {
            /*
             * Product is being diverted.  Hold gate extended while the
             * product clears the pusher, then retract.
             */
            uint32_t holdMs = (uint32_t)(sp.T_gate + (L / sp.v1) * 1000.0f + 30.0f);
            vTaskDelay(pdMS_TO_TICKS(holdMs));
            setGate(&g_gate2Ctrl, gate2DebugPin, false);

            /* Record in log — weight = 0.0 (never reached weighing sensor) */
            if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_sumL += L; g_cntAll++;
                appendLog(L, 0.0f, 0, 1);
                xSemaphoreGive(g_mutex);
            }
            continue;   /* diverted — skip weight / barcode / G3 / G4 */
        }
        /* Size OK: ensure gate stays retracted for normal product */
        setGate(&g_gate2Ctrl, gate2DebugPin, false);

        /* ── 3. Read weight sensor ────────────────────────────────────── */
        /*
         * Sensor window: product centre within ±10 % of L from d1.
         * Read at the exact centre → (d1 − L/2) / v1 seconds from fall edge.
         */
        int64_t wCentreUs = ts.fallEdgeUs +
            (int64_t)((sp.d1 - L / 2.0f) / sp.v1 * 1.0e6);
        waitUntilUs(wCentreUs);

        W = g_weightSensor;
        /* Poll up to ~10 ms in case we arrived at the very leading edge */
        for (int r = 0; r < 10 && W == 0.0f; r++) {
            vTaskDelay(1);
            W = g_weightSensor;
        }

        /* ── 4. Gate G3 — weight check ────────────────────────────────── */
        /*
         * G3 position: d2 cm from sensor.
         * G3 = true  → divert to Area 1  (weight abnormal)
         * G3 = false → let product pass  (weight OK)
         */
        bool weightOk = (W >= sp.W_min && W <= sp.W_max);

        int64_t g3AssertUs = ts.fallEdgeUs +
            (int64_t)(((sp.d2 - L) / sp.v1 * 1000.0f - sp.T_gate) * 1000.0f);
        waitUntilUs(g3AssertUs);
        setGate(&g_gate3Ctrl, gate3DebugPin, !weightOk);

        if (!weightOk) {
            uint32_t holdMs = (uint32_t)(sp.T_gate + (L / sp.v1) * 1000.0f + 30.0f);
            vTaskDelay(pdMS_TO_TICKS(holdMs));
            setGate(&g_gate3Ctrl, gate3DebugPin, false);

            if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_sumL += L; g_sumW += W; g_cntAll++;
                appendLog(L, W, 0, 1);
                xSemaphoreGive(g_mutex);
            }
            continue;   /* diverted — skip barcode / G4 */
        }
        setGate(&g_gate3Ctrl, gate3DebugPin, false);

        /* ── 5. Read barcode scanner ──────────────────────────────────── */
        /*
         * Scanner window: product centre within ±10 % of L from d3.
         * Read at the exact centre → (d3 − L/2) / v1 seconds from fall edge.
         * Returns 0 if outside window or scan fails.
         */
        int64_t bcCentreUs = ts.fallEdgeUs +
            (int64_t)((sp.d3 - L / 2.0f) / sp.v1 * 1.0e6);
        waitUntilUs(bcCentreUs);

        BC = g_barcodeReader;
        for (int r = 0; r < 10 && BC == 0; r++) {
            vTaskDelay(1);
            BC = g_barcodeReader;
        }

        /* ── 6. Gate G4 — routing ─────────────────────────────────────── */
        /*
         * Classification rule:
         *   L ≤ L_threshold AND W ≤ W_threshold → Area 2  (G4 = false)
         *   otherwise (large or heavy)           → Area 3  (G4 = true)
         * Products meeting exact threshold values satisfy the criterion (≤).
         *
         * G4 position: d4 cm from sensor.
         */
        bool isSmallLight = (L <= sp.L_threshold + 0.01f) && (W <= sp.W_threshold + 0.01f);

       int64_t g4AssertUs = ts.fallEdgeUs +
            (int64_t)(((sp.d4 - L) / sp.v1 * 1000.0f - sp.T_gate * 2.0f - 5.0f) * 1000.0f);
        waitUntilUs(g4AssertUs);
        setGate(&g_gate4Ctrl, gate4DebugPin, !isSmallLight); /* false=Conv2, true=Conv3 */

        /* Hold gate until product has safely transferred onto Conv2 or Conv3 */
        uint32_t holdMs = (uint32_t)(sp.T_gate + (L / sp.v1) * 1000.0f + 30.0f);
        vTaskDelay(pdMS_TO_TICKS(holdMs));
        setGate(&g_gate4Ctrl, gate4DebugPin, false);

        /* ── 7. Update statistics and circular log ────────────────────── */
        int destArea = isSmallLight ? 2 : 3;

        if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_sumL += L; g_sumW += W; g_cntAll++;
            if (isSmallLight) { g_sumL2 += L; g_sumW2 += W; g_cntA2++; }
            else              { g_sumL3 += L; g_sumW3 += W; g_cntA3++; }
            appendLog(L, W, BC, destArea);
            xSemaphoreGive(g_mutex);
        }
    }
}

// ============================================================================
// BACKGROUND TASK  (pinned to Core 1, priority 1)
//
// Responsibilities:
//   • Output "sortRT: ..." real-time status line every 1 second (115200 baud)
//   • Respond to serial commands: stat / reset / emergency
//   • Manage G1 (intake gate) for capacity control
// ============================================================================
void backgroundTask(void *pvParameters) {
    String   cmdBuf      = "";
    uint32_t lastStatusMs = millis();

    while (true) {

        /* ── G1 Capacity Control ──────────────────────────────────────── */
        /*
         * Only close intake gate when BOTH A2 and A3 are full.
         * Area 1 being full does not block intake since anomalies 
         * cannot be predicted in advance.
         */
        if (!g_emergency) {
            bool full = ((int)simAreaCount[1] >= sp.C2) &&
                        ((int)simAreaCount[2] >= sp.C3);
            g_gate1Ctrl = !full;
        }

        /* ── Serial Command Handler ───────────────────────────────────── */
        while (Serial.available() > 0) {
            char ch = (char)Serial.read();

            if (ch == '\n' || ch == '\r') {
                cmdBuf.trim();

                /* ---- "stat" : output average length and weight per area ---- */
                if (cmdBuf == "stat") {
                    float Lavg=0,L2avg=0,L3avg=0,Wavg=0,W2avg=0,W3avg=0;
                    if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                        if (g_cntAll>0){ Lavg =g_sumL /g_cntAll; Wavg =g_sumW /g_cntAll; }
                        if (g_cntA2 >0){ L2avg=g_sumL2/g_cntA2;  W2avg=g_sumW2/g_cntA2;  }
                        if (g_cntA3 >0){ L3avg=g_sumL3/g_cntA3;  W3avg=g_sumW3/g_cntA3;  }
                        xSemaphoreGive(g_mutex);
                    }
                    Serial.printf("sortSTAT: %.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                                  Lavg, L2avg, L3avg, Wavg, W2avg, W3avg);
                }
                /* ---- "reset" : clear all counters and state ---- */
                else if (cmdBuf == "reset") {
                    if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                        g_sumL =g_sumW =0.0f; g_cntAll=0;
                        g_sumL2=g_sumW2=0.0f; g_cntA2 =0;
                        g_sumL3=g_sumW3=0.0f; g_cntA3 =0;
                        memset(g_statusLog, 0, sizeof(g_statusLog));
                        g_logNext=g_logTotal=0;
                        xSemaphoreGive(g_mutex);
                    }
                    g_emergency=false;
                    g_gate1Ctrl=true; g_gate2Ctrl=false;
                    g_gate3Ctrl=false; g_gate4Ctrl=false;
                    /* No output required per specification */
                }
                /* ---- "emergency" : halt all gate and conveyor operations ---- */
                else if (cmdBuf == "emergency") {
                    g_emergency=true;
                    g_gate1Ctrl=false; g_gate2Ctrl=false;
                    g_gate3Ctrl=false; g_gate4Ctrl=false;
                    Serial.println("EMERGENCY: System halted");
                }
                cmdBuf = "";
            } else if (ch >= 32) {    /* accumulate printable characters only */
                cmdBuf += ch;
            }
        }

        /* ── sortRT Status Output (once per second) ───────────────────── */
        /*
         * Format:
         *   "sortRT: A1count,A2count,A3count,BC,L,W,Dest, ..."
         * Area counts are 3-digit zero-padded.
         * Product fields: barcodeID, length(1dp), weight(1dp), "A1"/"A2"/"A3"
         * Weight = 0.0 for products diverted before the weighing sensor.
         * BarcodeID = 0 for failed or unreached scans.
         */
        uint32_t nowMs = millis();
        if (nowMs - lastStatusMs >= 1000) {
            lastStatusMs = nowMs;

            char buf[640];
            int  pos = snprintf(buf, sizeof(buf), "sortRT: %03d,%03d,%03d",
                                (int)simAreaCount[0],
                                (int)simAreaCount[1],
                                (int)simAreaCount[2]);

            if (xSemaphoreTake(g_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                /* Determine how many valid entries are in the circular log */
                int count = (g_logTotal < STATUS_LOG_SIZE)
                            ? g_logTotal : STATUS_LOG_SIZE;
                /* Oldest entry is at (g_logNext - count + SIZE) % SIZE */
                int start = (g_logNext - count + STATUS_LOG_SIZE) % STATUS_LOG_SIZE;

                for (int i = 0; i < count && pos < (int)sizeof(buf) - 40; i++) {
                    int idx = (start + i) % STATUS_LOG_SIZE;
                    product_data_t &e = g_statusLog[idx];
                    const char *dStr = (e.destArea==1) ? "A1" :
                                       (e.destArea==2) ? "A2" : "A3";
                    pos += snprintf(buf + pos, sizeof(buf) - pos,
                                   ",%d,%.1f,%.1f,%s",
                                   e.barcodeID, e.measuredLength,
                                   e.measuredWeight, dStr);
                }
                xSemaphoreGive(g_mutex);
            }
            Serial.println(buf);
        }

        vTaskDelay(pdMS_TO_TICKS(50));   /* poll at 20 Hz for responsive commands */
    }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);

    /* --- Queues and synchronisation --- */
    g_edgeQueue = xQueueCreate(10, sizeof(product_timestamp_t));
    if (!g_edgeQueue) Serial.println("ERROR: edge queue creation failed!");

    g_mutex = xSemaphoreCreateMutex();
    if (!g_mutex) Serial.println("ERROR: mutex creation failed!");

    /* --- Debug GPIO initialisation --- */
    pinMode(gate2DebugPin, OUTPUT); digitalWrite(gate2DebugPin, LOW);
    pinMode(gate3DebugPin, OUTPUT); digitalWrite(gate3DebugPin, LOW);
    pinMode(gate4DebugPin, OUTPUT); digitalWrite(gate4DebugPin, LOW);

    /* --- Shared state initialisation --- */
    memset(g_statusLog, 0, sizeof(g_statusLog));
    g_logNext = g_logTotal = 0;
    g_emergency = false;

    /* --- Product processing task: Core 0, high priority --- */
    xTaskCreatePinnedToCore(
        productProcessingTask,  // task function
        "ProductProcessor",     // name
        8192,                   // stack (bytes) — enlarged for string ops
        NULL,                   // parameter
        10,                     // priority
        NULL,                   // handle
        0);                     // Core 0

    /* --- Background / status / command task: Core 1, low priority --- */
    xTaskCreatePinnedToCore(
        backgroundTask,
        "BackgroundTask",
        8192,
        NULL,
        1,
        NULL,
        1);                     // Core 1

    /* --- Start simulator LAST --- */
    startSimulator();
}

void loop() {
    vTaskDelay(portMAX_DELAY);  /* all work done in FreeRTOS tasks */
}


/******************************************** END OF STUDENT CODE *****************************************/
/*!!!!!!!!!!!!!!!!!!!!!!!!!!! ANY CODE BELOW THIS LINE SHOULD NOT BE MODIFIED !!!!!!!!!!!!!!!!!!!!!!!!!!!*/
/*================================ START OF SIMULATOR ENGINE ============================================*/

volatile int currentProductIndex = 0;
const int MAX_SCHEDULERS = 4;
ProductScheduler g_schedulers[MAX_SCHEDULERS];

static inline uint64_t distanceToMicros(float distance_cm, float speed_cm_s) {
    double tSec = (double)distance_cm / (double)speed_cm_s;
    return (uint64_t)(tSec * 1e6);
}

void fillProductEvents(ProductScheduler &sch) {
    const Product &p = sch.product;
    sch.totalEvents = 0;
    sch.currentEventIndex = 0;

    auto &events = sch.events;
    int idx = 0;

    uint64_t leadTime = distanceToMicros(DIST_LEAD, sp.v1);

    // Determine product's ground-truth path
    bool sizeOk   = (p.length >= sp.L_min && p.length <= sp.L_max);
    bool weightOk = (p.weight >= sp.W_min && p.weight <= sp.W_max);
    bool isSmallLight = sizeOk && weightOk &&
                        (p.length <= sp.L_threshold) && (p.weight <= sp.W_threshold);

    // Pre-compute destination area index (0=A1, 1=A2, 2=A3)
    int destArea;
    if (!sizeOk) destArea = 0;
    else if (!weightOk) destArea = 0;
    else if (isSmallLight) destArea = 1;
    else destArea = 2;

    // 1. Obstruction sensor: front edge arrives
    events[idx].triggerTimeMicros = leadTime;
    events[idx].eventType = ProductEventType::OBSTRUCTION_SENSOR_RISE;
    events[idx].gateExpected = 0;
    events[idx].destArea = 0;
    idx++;

    // 2. Obstruction sensor: back edge leaves
    uint64_t fallTime = distanceToMicros(p.length, sp.v1);
    events[idx].triggerTimeMicros = leadTime + fallTime;
    events[idx].eventType = ProductEventType::OBSTRUCTION_SENSOR_FALL;
    events[idx].gateExpected = 0;
    events[idx].destArea = 0;
    idx++;

    // 3. G2 check (size gate) - front edge at d0
    // G2: true=divert (size abnormal), expected true if !sizeOk
    uint64_t g2Time = distanceToMicros(sp.d0, sp.v1) + leadTime;
    events[idx].triggerTimeMicros = g2Time;
    events[idx].eventType = ProductEventType::G2_CHECK;
    events[idx].gateExpected = sizeOk ? 0 : 1;
    events[idx].destArea = 0;
    idx++;

    if (!sizeOk) {
        // Product diverted at G2 -> Area 1
        events[idx].triggerTimeMicros = g2Time + 5000;
        events[idx].eventType = ProductEventType::ARRIVE_DESTINATION;
        events[idx].gateExpected = 0;
        events[idx].destArea = 0;
        idx++;

        events[idx].triggerTimeMicros = g2Time + 10000;
        events[idx].eventType = ProductEventType::FINISH;
        events[idx].gateExpected = 0;
        events[idx].destArea = 0;
        idx++;
    } else {
        // 4. Weight sensor window
        uint64_t centerAtWeight = distanceToMicros(sp.d1 + p.length / 2.0f, sp.v1) + leadTime;
        uint64_t halfWindowW = distanceToMicros(p.length * 0.1f, sp.v1);
        events[idx].triggerTimeMicros = centerAtWeight - halfWindowW;
        events[idx].eventType = ProductEventType::WEIGHT_SENSOR_ENTER_WINDOW;
        events[idx].gateExpected = 0;
        events[idx].destArea = 0;
        idx++;

        events[idx].triggerTimeMicros = centerAtWeight + halfWindowW;
        events[idx].eventType = ProductEventType::WEIGHT_SENSOR_EXIT_WINDOW;
        events[idx].gateExpected = 0;
        events[idx].destArea = 0;
        idx++;

        // 5. G3 check (weight gate) - front edge at d2
        // G3: true=divert (weight abnormal), expected true if !weightOk
        uint64_t g3Time = distanceToMicros(sp.d2, sp.v1) + leadTime;
        events[idx].triggerTimeMicros = g3Time;
        events[idx].eventType = ProductEventType::G3_CHECK;
        events[idx].gateExpected = weightOk ? 0 : 1;
        events[idx].destArea = 0;
        idx++;

        if (!weightOk) {
            // Product diverted at G3 -> Area 1
            events[idx].triggerTimeMicros = g3Time + 5000;
            events[idx].eventType = ProductEventType::ARRIVE_DESTINATION;
            events[idx].gateExpected = 0;
            events[idx].destArea = 0;
            idx++;

            events[idx].triggerTimeMicros = g3Time + 10000;
            events[idx].eventType = ProductEventType::FINISH;
            events[idx].gateExpected = 0;
            events[idx].destArea = 0;
            idx++;
        } else {
            // 6. Barcode sensor window
            uint64_t centerAtBarcode = distanceToMicros(sp.d3 + p.length / 2.0f, sp.v1) + leadTime;
            uint64_t halfWindowB = distanceToMicros(p.length * 0.1f, sp.v1);
            events[idx].triggerTimeMicros = centerAtBarcode - halfWindowB;
            events[idx].eventType = ProductEventType::BARCODE_SENSOR_ENTER_WINDOW;
            events[idx].gateExpected = 0;
            events[idx].destArea = 0;
            idx++;

            events[idx].triggerTimeMicros = centerAtBarcode + halfWindowB;
            events[idx].eventType = ProductEventType::BARCODE_SENSOR_EXIT_WINDOW;
            events[idx].gateExpected = 0;
            events[idx].destArea = 0;
            idx++;

            // 7. G4 check (routing gate) - front edge at d4
            // G4: false=Conv2/Area2, true=Conv3/Area3
            uint64_t g4Time = distanceToMicros(sp.d4, sp.v1) + leadTime;
            events[idx].triggerTimeMicros = g4Time;
            events[idx].eventType = ProductEventType::G4_CHECK;
            events[idx].gateExpected = isSmallLight ? 0 : 1;
            events[idx].destArea = 0;
            idx++;

            // 8. Arrive at destination area
            uint64_t arriveTime;
            if (isSmallLight) {
                arriveTime = g4Time + distanceToMicros(sp.d5, sp.v2);
            } else {
                arriveTime = g4Time + distanceToMicros(sp.d6, sp.v3);
            }
            events[idx].triggerTimeMicros = arriveTime;
            events[idx].eventType = ProductEventType::ARRIVE_DESTINATION;
            events[idx].gateExpected = 0;
            events[idx].destArea = destArea;
            idx++;

            events[idx].triggerTimeMicros = arriveTime + 5000;
            events[idx].eventType = ProductEventType::FINISH;
            events[idx].gateExpected = 0;
            events[idx].destArea = 0;
            idx++;
        }
    }

    sch.totalEvents = idx;

    // Sort events by time
    for (int i = 0; i < sch.totalEvents - 1; i++) {
        for (int j = i + 1; j < sch.totalEvents; j++) {
            if (events[i].triggerTimeMicros > events[j].triggerTimeMicros) {
                ProductEvent tmp = events[i];
                events[i] = events[j];
                events[j] = tmp;
            }
        }
    }
}

void printProductEvents(const ProductScheduler &sch) {
    Serial.println("===== Product Event Timeline =====");
    Serial.printf("Length: %.2f cm  Weight: %.2f g  Barcode: %d\n",
                  sch.product.length, sch.product.weight, sch.product.barcodeID);

    bool sizeOk = (sch.product.length >= sp.L_min && sch.product.length <= sp.L_max);
    bool weightOk = (sch.product.weight >= sp.W_min && sch.product.weight <= sp.W_max);
    const char* dest = "???";
    if (!sizeOk) dest = "Area1(size)";
    else if (!weightOk) dest = "Area1(weight)";
    else if (sch.product.length <= sp.L_threshold && sch.product.weight <= sp.W_threshold) dest = "Area2";
    else dest = "Area3";
    Serial.printf("Expected destination: %s\n", dest);

    for (int i = 0; i < sch.totalEvents; i++) {
        const ProductEvent &evt = sch.events[i];
        float timeMs = evt.triggerTimeMicros / 1000.0f;
        Serial.printf("  %d: %.3f ms - ", i, timeMs);
        switch (evt.eventType) {
            case ProductEventType::OBSTRUCTION_SENSOR_RISE:   Serial.println("OBSTRUCTION_RISE"); break;
            case ProductEventType::OBSTRUCTION_SENSOR_FALL:   Serial.println("OBSTRUCTION_FALL"); break;
            case ProductEventType::G2_CHECK:                  Serial.println("G2_CHECK (size)"); break;
            case ProductEventType::WEIGHT_SENSOR_ENTER_WINDOW:Serial.println("WEIGHT_ENTER"); break;
            case ProductEventType::WEIGHT_SENSOR_EXIT_WINDOW: Serial.println("WEIGHT_EXIT"); break;
            case ProductEventType::G3_CHECK:                  Serial.println("G3_CHECK (weight)"); break;
            case ProductEventType::BARCODE_SENSOR_ENTER_WINDOW:Serial.println("BARCODE_ENTER"); break;
            case ProductEventType::BARCODE_SENSOR_EXIT_WINDOW:Serial.println("BARCODE_EXIT"); break;
            case ProductEventType::G4_CHECK:                  Serial.println("G4_CHECK (route)"); break;
            case ProductEventType::ARRIVE_DESTINATION:        Serial.println("ARRIVE_DESTINATION"); break;
            case ProductEventType::FINISH:                    Serial.println("FINISH"); break;
            default: Serial.println("UNKNOWN"); break;
        }
    }
    Serial.println("==================================");
}

// Hardware timer ISR - executes product events
void ARDUINO_ISR_ATTR onTimerInterrupt(void* arg) {
    ProductScheduler* sch = (ProductScheduler*)arg;
    hw_timer_t* timer = sch->timerHandle;

    if (!timer) return;

    if (sch->currentEventIndex >= sch->totalEvents) {
        timerEnd(timer);
        sch->timerHandle = nullptr;
        return;
    }

    // Get current event
    ProductEvent evt = sch->events[sch->currentEventIndex];
    sch->currentEventIndex++;

    // Execute event logic (no floating-point comparisons - all pre-computed)
    int evtType = (int)evt.eventType;

    if (evtType == (int)ProductEventType::OBSTRUCTION_SENSOR_RISE) {
        g_obstructionSensor = true;
        digitalWrite(g_obstructionSensorPin, HIGH);
        obstructionSensorInterrupt();
    }
    else if (evtType == (int)ProductEventType::OBSTRUCTION_SENSOR_FALL) {
        g_obstructionSensor = false;
        digitalWrite(g_obstructionSensorPin, LOW);
        obstructionSensorInterrupt();
    }
    else if (evtType == (int)ProductEventType::WEIGHT_SENSOR_ENTER_WINDOW) {
        g_weightSensor = sch->product.weight;
    }
    else if (evtType == (int)ProductEventType::WEIGHT_SENSOR_EXIT_WINDOW) {
        g_weightSensor = 0.0f;
    }
    else if (evtType == (int)ProductEventType::BARCODE_SENSOR_ENTER_WINDOW) {
        g_barcodeReader = sch->product.barcodeID;
    }
    else if (evtType == (int)ProductEventType::BARCODE_SENSOR_EXIT_WINDOW) {
        g_barcodeReader = 0;
    }
    else if (evtType == (int)ProductEventType::G2_CHECK) {
        // G2: true=divert. Pre-computed expected value in gateExpected
        if ((int)g_gate2Ctrl != evt.gateExpected) {
            errorGateCNT[0]++;
        }
    }
    else if (evtType == (int)ProductEventType::G3_CHECK) {
        // G3: true=divert. Pre-computed expected value in gateExpected
        if ((int)g_gate3Ctrl != evt.gateExpected) {
            errorGateCNT[1]++;
        }
    }
    else if (evtType == (int)ProductEventType::G4_CHECK) {
        // G4: false=Conv2, true=Conv3. Pre-computed expected value
        if ((int)g_gate4Ctrl != evt.gateExpected) {
            errorGateCNT[2]++;
        }
    }
    else if (evtType == (int)ProductEventType::ARRIVE_DESTINATION) {
        simAreaCount[evt.destArea]++;
    }
    else if (evtType == (int)ProductEventType::FINISH) {
        digitalWrite(sch->debugPin, LOW);
    }

    // Set up next event or end timer
    if (sch->currentEventIndex < sch->totalEvents) {
        timerAlarm(timer, sch->events[sch->currentEventIndex].triggerTimeMicros, false, 0);
    } else {
        timerEnd(timer);
        sch->timerHandle = nullptr;
    }
}

hw_timer_t* allocateTimerForProduct(ProductScheduler &sch) {
    digitalWrite(sch.debugPin, HIGH);
    fillProductEvents(sch);

    hw_timer_t* timer = timerBegin(1000000);  // 1MHz = 1us resolution
    if (!timer) return nullptr;

    sch.timerHandle = timer;
    timerAttachInterruptArg(timer, &onTimerInterrupt, (void*)&sch);

    if (sch.totalEvents > 0) {
        digitalWrite(sch.debugPin, LOW);
        timerWrite(timer, 0);
        timerAlarm(timer, sch.events[0].triggerTimeMicros, false, 0);
    }
    return timer;
}

// Status reporting task - prints simulator state periodically
void statusReportTask(void *pvParameters) {
    vTaskDelay(2000 / portTICK_PERIOD_MS);  // Initial delay
    while (true) {
        Serial.printf("[SIM] Products loaded: %d/%d | Area counts: A1=%d A2=%d A3=%d | Gate errors: G2=%d G3=%d G4=%d\n",
                      currentProductIndex, numProducts,
                      simAreaCount[0], simAreaCount[1], simAreaCount[2],
                      errorGateCNT[0], errorGateCNT[1], errorGateCNT[2]);

        // Check if all products finished
        if (currentProductIndex >= numProducts) {
            bool allDone = true;
            for (int i = 0; i < MAX_SCHEDULERS; i++) {
                if (g_schedulers[i].timerHandle != nullptr) {
                    allDone = false;
                    break;
                }
            }
            if (allDone) {
                int totalArrived = simAreaCount[0] + simAreaCount[1] + simAreaCount[2];
                Serial.println("\n=== SIMULATION COMPLETE ===");
                Serial.printf("Total products processed: %d/%d\n", totalArrived, numProducts);
                Serial.printf("Area 1: %d  Area 2: %d  Area 3: %d\n",
                              simAreaCount[0], simAreaCount[1], simAreaCount[2]);
                Serial.printf("Gate errors: G2=%d  G3=%d  G4=%d\n",
                              errorGateCNT[0], errorGateCNT[1], errorGateCNT[2]);
                if (errorGateCNT[0] == 0 && errorGateCNT[1] == 0 && errorGateCNT[2] == 0) {
                    Serial.println("Result: ALL GATES CORRECT!");
                } else {
                    Serial.println("Result: GATE ERRORS DETECTED - check your control logic");
                }
                Serial.println("===========================\n");
                vTaskDelete(NULL);
                return;
            }
        }
        vTaskDelay(2000 / portTICK_PERIOD_MS);
    }
}

// Product loading task - loads products at fixed intervals, checks G1 gate
void productLoadingTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (true) {
        if (currentProductIndex < numProducts) {
            // Check G1 intake gate
            if (g_gate1Ctrl) {
                bool schedulerFound = false;
                for (int i = 0; i < MAX_SCHEDULERS; i++) {
                    if (g_schedulers[i].timerHandle == nullptr) {
                        g_schedulers[i].product = productArray[currentProductIndex];
                        g_schedulers[i].debugPin = DEBUG_PIN + currentProductIndex % 3;

                        hw_timer_t* t = allocateTimerForProduct(g_schedulers[i]);
                        if (!t) {
                            Serial.println("ERROR: No hardware timer available!");
                        } else {
                            currentProductIndex++;
                            schedulerFound = true;
                        }
                        break;
                    }
                }
                if (!schedulerFound) {
                    // No scheduler available this cycle, will retry next interval
                }
            } else {
                // G1 is closed - product blocked at intake
                // The product remains in the queue, will be loaded when G1 opens
            }
        }
        vTaskDelayUntil(&xLastWakeTime, sp.productInterval / portTICK_PERIOD_MS);
    }
}

void startSimulator(void) {
    // Generate parameters from student number
    generateParameters(STUDENT_NUMBER);
    printParameters();

    // Generate test product array
    generateProductArray();

    Serial.printf("\nGenerated %d test products:\n", numProducts);
    for (int i = 0; i < numProducts; i++) {
        bool sizeOk = (productArray[i].length >= sp.L_min && productArray[i].length <= sp.L_max);
        bool weightOk = (productArray[i].weight >= sp.W_min && productArray[i].weight <= sp.W_max);
        const char* dest;
        if (!sizeOk) dest = "A1(size)";
        else if (!weightOk) dest = "A1(weight)";
        else if (productArray[i].length <= sp.L_threshold && productArray[i].weight <= sp.W_threshold) dest = "A2";
        else dest = "A3";
        Serial.printf("  [%d] L=%.2f W=%.2f BC=%d -> %s\n",
                      i, productArray[i].length, productArray[i].weight, productArray[i].barcodeID, dest);
    }
    Serial.println();

    // Setup GPIO pins
    pinMode(g_obstructionSensorPin, OUTPUT);
    pinMode(DEBUG_PIN, OUTPUT);
    pinMode(DEBUG_PIN + 1, OUTPUT);
    pinMode(DEBUG_PIN + 2, OUTPUT);
    digitalWrite(DEBUG_PIN, LOW);
    digitalWrite(DEBUG_PIN + 1, LOW);
    digitalWrite(DEBUG_PIN + 2, LOW);

    // Initialize sensor outputs
    g_obstructionSensor = false;
    g_barcodeReader = 0;
    g_weightSensor = 0.0f;

    // Initialize gate controls to default
    g_gate1Ctrl = true;
    g_gate2Ctrl = false;
    g_gate3Ctrl = false;
    g_gate4Ctrl = false;

    // Reset counters
    currentProductIndex = 0;
    for (int i = 0; i < MAX_SCHEDULERS; i++) {
        g_schedulers[i].timerHandle = nullptr;
    }
    for (int i = 0; i < 3; i++) {
        errorGateCNT[i] = 0;
        simAreaCount[i] = 0;
    }

    // Create product loading task (highest priority)
    xTaskCreate(
        productLoadingTask,
        "ProductLoader",
        2048,
        NULL,
        configMAX_PRIORITIES - 1,
        NULL
    );

    // Create status reporting task
    xTaskCreate(
        statusReportTask,
        "StatusReport",
        2048,
        NULL,
        1,
        NULL
    );

    Serial.println("=== SmartSort Simulator Started ===\n");
}
