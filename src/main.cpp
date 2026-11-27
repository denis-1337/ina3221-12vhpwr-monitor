#include "INA3221.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128 //  OLED display width, in pixels
#define SCREEN_HEIGHT 64 //  OLED display height, in pixels
#define OLED_RESET     -1 //  Reset pin # (or -1 if sharing Arduino reset pin)
#define SCREEN_ADDRESS 0x3C // < See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32

//  ---------------------------------------------------------------------------
// Thresholds and time constants
//  ---------------------------------------------------------------------------

// Above this max-min difference (averaged values, in mA), the difference on the
// max-current channel is shown on the display and its bar is filled completely.
#define MIN_DIFFERENCE_MA 1500.0f

// Above this max-min difference in percent (diffPct: max = 100 %, min = x %,
// diff = 100 - x), the warning stage applies: short warning beep (100 ms, every 3 s),
// but only after BEEP_DELAY_MS of continuous exceedance.
#define WARN_DIFFERENCE_PCT 25

// Above this max-min difference in percent (diffPct): ALARM:
// - 10 s timer runs (alarmStart), beep every 3 s (500 ms)
// - after ALARM_HOLD_MS without reset => output triggers (PC shuts down)
#define ALARM_DIFFERENCE_PCT 30

// Duration (ms) that the ALARM must be sustained without a reset.
// Reset = max-min difference falls below ALARM_DIFFERENCE_PCT.
#define ALARM_HOLD_MS 10000UL

// The buzzer starts only after this time (ms) of UNINTERRUPTED exceedance
// of the respective percent limit (WARNING or ALARM). Dropping below the limit
// immediately resets the timer => no beeping for short spikes.
#define BEEP_DELAY_MS 5000UL

// Interval (ms) for average update, alarm evaluation and display refresh.
#define DISPLAY_TICK_MS 200UL

// Time constant tau (s) of the IIR low-pass filter per channel.
// tau = 4.0 s provides strong low-pass filtering per channel;
// a step reaches about 95 % of its final value after ~3 * tau (~12 s).
#define TAU_S 4.0f

// Pin for the output signal (D3)
#define OUTPUT_PIN 3

// Buzzer pin (D4)
#define PIEZO_PIN 4

// Threshold for the difference between the average and the minimum channel (mA)
#define DIFFERENCE_THRESHOLD_MA 1000.0f

// X and Y offsets for display positioning
int offsetx1 = 0; // offset for the left side (current values as text)
int offsetx2 = 0; // offset for the bar chart and the total at the bottom
int offsetY = 0;

// Variables for OLED display wear prevention
static int displayOffsetDirection = 1; // Shift direction: 1 = forward, -1 = backward
static int displayOffsetCount = 0;    // counter for the current shift
static unsigned long lastOffsetChangeTime = 0; // time of the last offset change

INA3221 INA(0x40);
INA3221 INA2(0x41);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

//  ---------------------------------------------------------------------------
// Buzzer (NON-BLOCKING): digitalWrite + end time; beepUpdate() stops the tone
// at the right time, so no beep blocks the 200 ms tick any more.
//  ---------------------------------------------------------------------------
static bool beepActive = false;
static unsigned long beepUntil = 0;

void beepStart(unsigned long duration_ms)
{
  if (beepActive) return; // already running, do not interrupt
  beepActive = true;
  beepUntil = millis() + duration_ms;
  digitalWrite(PIEZO_PIN, HIGH);
}

void beepUpdate()
{
  if (beepActive && millis() >= beepUntil) {
    beepActive = false;
    digitalWrite(PIEZO_PIN, LOW);
  }
}

void setup()
{
  pinMode(OUTPUT_PIN, OUTPUT);
  // Initialize serial communication immediately
  Serial.begin(115200);

  // Initialize I2C explicitly
  Wire.begin();

  Wire.setClock(400000); // set to 400 kHz (standard for I2C)

  //  SSD1306_SWITCHCAPVCC = generate display voltage from 3.3V internally
  if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    for(;;); //  Don't proceed, loop forever
  }

  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(0); // 0-255

  //  Clear the buffer
  display.clearDisplay();

  // Configure the buzzer pin as output
  pinMode(PIEZO_PIN, OUTPUT);
  digitalWrite(PIEZO_PIN, LOW); // buzzer off

  // Try to initialize the first INA3221
  if (!INA.begin() )
  {
    Serial.println("could not connect to INA at 0x40. Fix and Reboot");
    while(1); //  Stop execution if connection fails
  }
  else
  {
    Serial.print("Found INA1: \t");
    Serial.println(INA.getAddress());
  }

  // Try to initialize the second INA3221
  if (!INA2.begin() )
  {
    Serial.println("could not connect to INA at 0x41. Fix and Reboot");
    while(1); //  Stop execution if connection fails
  }
  else
  {
    Serial.print("Found INA2: \t");
    Serial.println(INA2.getAddress());
  }

  //  Set default shunt resistors (adjust as needed for your hardware)
  INA.setShuntR(0, 0.005);
  INA.setShuntR(1, 0.005);
  INA.setShuntR(2, 0.005);

  INA2.setShuntR(0, 0.005);
  INA2.setShuntR(1, 0.005);
  INA2.setShuntR(2, 0.005);

  // Strong internal integration AS IN THE ORIGINAL (intentionally not shortened;
  // it is fast enough for the live display).
  // Shunt conversion 7 = 824 us (long low-pass integral), bus 7, average 3 =
  // 8 conversions => ~6.6 ms smoothed average per channel.
  // 
  // The main protection against interference/phantom differences is that all 6
  // channels are read quasi-simultaneously per pass (no gaps, randomized order):
  // the common load fluctuation (GPU) is common-mode and cancels out
  // within each pass. Internal integration + randomization
  // (order, jitter between passes) = layers of protection.
  INA.setBusVoltageConversionTime(7);
  INA.setShuntVoltageConversionTime(7);

  INA2.setBusVoltageConversionTime(7);
  INA2.setShuntVoltageConversionTime(7);

  //  Enable all channels
  INA.enableChannel(0);
  INA.enableChannel(1);
  INA.enableChannel(2);

  INA2.enableChannel(0);
  INA2.enableChannel(1);
  INA2.enableChannel(2);

  // Internal averaging as in the original (3 = 8 conversions).
  INA.setAverage(2);
  INA2.setAverage(2);

  // Random seed with real entropy (A0 is floating => analog noise).
  // Needed for randomizing the order and the jitter
  // in the sampling loop.
  randomSeed(analogRead(A0) ^ (micros() & 0xFFFF));

  Serial.println("Setup completed successfully");
}

void loop()
{
  // --- Sampling accumulator: all RAW measurements since the last 200 ms tick ---
  static float batchSum[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; //  mA
  static float batchPower_mW = 0.0f;               //  V * mA = mW
  static uint16_t batchPasses = 0;                 // passes since last tick (1 pass = all 6 channels)
  static int16_t rawCurrent[6] = {0, 0, 0, 0, 0, 0}; // mA, latest raw reading per channel
  static uint8_t order[6] = {0, 1, 2, 3, 4, 5};    // shuffle order (values 0-5)

  // --- IIR low-pass state: the entire "memory" of the averager (no buffer!) ---
  //  y[k] = y[k-1] + alpha * (x[k] - y[k-1]),  alpha = 1 - exp(-dt / TAU_S)
  // O(1) per channel and tick: 1 multiplication + 1 addition, no array,
  // no division over a window.
  static float avg[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; // mA, filtered value per channel
  static bool avgInitialized = false;
  static unsigned long lastAvgTime = 0;

  // --- Alarm: time-based (start timestamp instead of a countdown counter) ---
  static unsigned long alarmStart = 0;  // 0 = no alarm, otherwise millis() at alarm start
  static unsigned long warnStart = 0;   // 0 = warning limit not exceeded
  static unsigned long lastBeepTime = 0;

  // Total power of the last tick (W) for the display at the bottom
  static float totalPower_W = 0.0f;

  static unsigned long lastTickTime = 0;

  unsigned long currentTime = millis();

  // Non-blocking beep: let the current tone run to its end
  beepUpdate();

  // OLED display wear prevention: shift the offset values by 1 pixel every 10 s
  if (currentTime - lastOffsetChangeTime >= 10000) {
    // Change the offset values
    offsetx1 += displayOffsetDirection;  // increase by 1 pixel
    offsetx2 -= displayOffsetDirection; // decrease by 1 pixel

    // Update the shift counter
    displayOffsetCount += displayOffsetDirection;

    // After 5 pixels of shift, reverse direction
    if (abs(displayOffsetCount) >= 5) {
      displayOffsetDirection *= -1;  // reverse direction
      displayOffsetCount = 0;        // reset counter
    }

    lastOffsetChangeTime = currentTime;
  }

  // --- Randomized, quasi-simultaneous sampling (still via shuffling) ---
  // 
  // IMPORTANT: The load (GPU) fluctuates as common-mode at the same time on
  // all 6 phases. Therefore all 6 channels are read WITHOUT gaps (back-to-back,
  // in random order) => the common fluctuation cancels out
  // almost completely within each pass.
  // 
  // Anti-interference (decorrelation, as before): (1) channel order
  // randomized per pass with Fisher-Yates, (2) jitter ONLY between
  // passes (breaks the fixed pass repetition frequency).
  unsigned long batchStart = micros();
  while (micros() - batchStart < 30000UL)
  {
    // (1) Fisher-Yates shuffle: re-order the 6 channels for every pass
    for (int k = 5; k > 0; k--) {
      int j = random(k + 1);
      int t = order[k]; order[k] = order[j]; order[j] = t;
    }
    // Read all 6 channels without gaps => quasi-simultaneous
    for (int p = 0; p < 6; p++) {
      int ch = order[p];
      float cur, bv;
      if (ch < 3) {
        // INA1: hardware channel ch (0,1,2) => array index ch (0,1,2)
        cur = INA.getCurrent_mA(ch);          // shunt read
        bv  = INA.getBusVoltage(ch);          // bus read
      } else {
        // INA2: hardware channel ch-3 (0,1,2) => array index ch (3,4,5)
        int ch2 = ch - 3;                     // hardware channel 0,1,2
        cur = INA2.getCurrent_mA(ch2);        // shunt read
        bv  = INA2.getBusVoltage(ch2);        // bus read
      }
      // Store RAW value (thin live bar) + add to the tick accumulator
      rawCurrent[ch] = (int16_t)cur;
      batchSum[ch]   += cur;
      batchPower_mW  += bv * cur;             //  Volt * mA = mW
    }
    // 1 pass = all 6 channels => exactly ONE pass count per iteration
    // (do not divide by samples, otherwise average + power would be /6!)
    batchPasses++;
    // (2) jitter ONLY between passes
    delayMicroseconds(random(0, 4000));
  }

  // --- Every 200 ms: IIR average update + alarm evaluation + display refresh ---
  if (currentTime - lastTickTime >= DISPLAY_TICK_MS) {
    lastTickTime = currentTime;

    // IIR update: average of the RAW measurements collected in the tick per
    // channel as new sample x; update is O(1) (no window to iterate over).
    // alpha adapts to the actual (slightly drifting) tick duration.
    if (batchPasses > 0) {
      float dt = (float)(currentTime - lastAvgTime) / 1000.0f;
      if (dt <= 0.0f) dt = 0.001f;
      float alpha = 1.0f - expf(-dt / TAU_S);

      for (int ch = 0; ch < 6; ch++) {
        float x = batchSum[ch] / (float)batchPasses;
        if (!avgInitialized) {
          avg[ch] = x;  // start = first measurement (no ramp-up from 0)
        } else {
          avg[ch] += alpha * (x - avg[ch]);
        }
      }
      avgInitialized = true;
      lastAvgTime = currentTime;

      // Total power of the tick (W) for the display at the bottom:
      // batchPower_mW is the sum over ALL 6 channels per pass,
      // so divide by passes (not by individual samples)!
      totalPower_W = (batchPower_mW / (float)batchPasses) / 1000.0f;

      // Reset the batch
      for (int ch = 0; ch < 6; ch++) batchSum[ch] = 0.0f;
      batchPower_mW = 0.0f;
      batchPasses = 0;
    }

    // max/min across the averaged (IIR-filtered) channels
    float minCurrent = avg[0];
    float maxCurrent = avg[0];
    int maxChannel = 0;
    int minChannel = 0;
    for (int ch = 1; ch < 6; ch++) {
      if (avg[ch] < minCurrent) {
        minCurrent = avg[ch];
        minChannel = ch;
      }
      if (avg[ch] > maxCurrent) {
        maxCurrent = avg[ch];
        maxChannel = ch;
      }
    }
    float diffCurrent = maxCurrent - minCurrent;

    // Percentage display (bottom right): difference between max and
    // min average as % of max (always positive, max - min).
    // Below ~1 mA max, the ratio is just noise => show "--".
    bool pctValid = (maxCurrent > 1.0f);
    int diffPct = 0;
    if (pctValid) {
      diffPct = (int)lroundf((diffCurrent / maxCurrent) * 100.0f);
    }

    // Average across all channels + difference to the minimum channel (for display)
    float sumAllChannels = 0.0f;
    for (int ch = 0; ch < 6; ch++) sumAllChannels += avg[ch];
    float averageAllChannels = sumAllChannels / 6.0f;
    float diffFromAverage = averageAllChannels - minCurrent;
    bool showNegativeMinValue = (diffFromAverage > DIFFERENCE_THRESHOLD_MA);

    // --- Alarm evaluation (time-based, no counter any more) ---
    // Trigger: max-min difference in % of max (diffPct), no longer in mA
    // Beep only after BEEP_DELAY_MS of continuous exceedance;
    // the 10 s timer for the output still starts immediately.
    if (diffPct > ALARM_DIFFERENCE_PCT) {
      if (alarmStart == 0) {
        // Limit newly exceeded => start timer, no beep yet
        alarmStart = currentTime;
      }
      if (currentTime - alarmStart >= BEEP_DELAY_MS &&
          (lastBeepTime == 0 || currentTime - lastBeepTime >= 3000UL)) {
        // Exceeded for 5 s straight => 500 ms beep, then every 3 s
        beepStart(500);
        lastBeepTime = currentTime;
      }
      warnStart = 0; // alarm takes priority, warning timer not needed
      // 10 s without reset (limit stayed exceeded) => trigger output
      if (currentTime - alarmStart >= ALARM_HOLD_MS) {
        Serial.println("Alarm: 10 s without reset - output triggered (PC shutdown)");
        digitalWrite(OUTPUT_PIN, HIGH);
        delay(200);
        digitalWrite(OUTPUT_PIN, LOW);
        while (true) {
         delay(5000); 
          // wait forever
        digitalWrite(OUTPUT_PIN, HIGH);
        delay(200);
        digitalWrite(OUTPUT_PIN, LOW);

        }
      }
    } else {
      // Reset: values drop below the alarm limit
      alarmStart = 0;

      // Warning stage: diffPct above WARNING but not above ALARM limit.
      // The same 5 s hold without interruption applies here.
      if (diffPct > WARN_DIFFERENCE_PCT) {
        if (warnStart == 0) warnStart = currentTime;
        if (currentTime - warnStart >= BEEP_DELAY_MS &&
            (lastBeepTime == 0 || currentTime - lastBeepTime >= 3000UL)) {
          beepStart(100);
          lastBeepTime = currentTime;
        }
      } else {
        warnStart = 0; // interruption => reset the timer completely
      }
    }

    // --- Display: full refresh with all values (thick bar = average,
    // thin bar = live raw value, text values as before) ---
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    //  Define bar dimensions and spacing
    const int barWidth = 7;
    const int barSpacing = 3;
    const int maxHeight = 60; //  Maximum height of bars in pixels (for 10A)
    const int startX = 70; //  Starting x position for first bar

    const int channelYOffset = 9; //  Y offset for each channel line
    const int barYPosition = 56;  //  Y position where bars start

    for (int ch = 0; ch < 6; ch++)
    {
      // Text value from the averaged (IIR-filtered) value (amperes)
      float current_A = avg[ch] / 1000.0f;

      //  Draw channel label
      display.setCursor(0 + offsetx1, (ch * channelYOffset) + offsetY);
      display.print(current_A, 2);

      //  Add difference value for the channel with maximum current
      if (ch == maxChannel && diffCurrent > MIN_DIFFERENCE_MA) {
        display.print(" ");
        display.print(diffCurrent / 1000.0f, 1);
      }

      // For the minimum channel, show a negative value when the threshold is exceeded
      if (ch == minChannel && showNegativeMinValue) {
        display.print(" -");
        display.print(diffFromAverage / 1000.0f, 1);
      }

      //  Calculate bar height (max 10A = 60 pixels)
      int barHeight = (int)(current_A * maxHeight / 10.0f);
      if (barHeight > maxHeight) barHeight = maxHeight;

      //  Ensure minimum height for visibility
      if (barHeight < 1) barHeight = 1;

      // Calculate x position for this bar (WITHOUT offsetx2 - it is added exactly ONCE
      // when drawing; otherwise the bar and the live bar drift relative to each
      // other when the wear-prevention offset changes)
      int x = startX + ch * (barWidth + barSpacing);

      // If the difference exceeds the minimum difference, fill the
      // corresponding bar completely
      if (diffCurrent >= MIN_DIFFERENCE_MA && ch == maxChannel) {
        display.fillRect(x + offsetx2, (barYPosition - barHeight) + offsetY, barWidth, barHeight, SSD1306_WHITE);
      } else {
        display.drawRect(x + offsetx2, (barYPosition - barHeight) + offsetY, barWidth, barHeight, SSD1306_WHITE);
      }

      // Thin bar (live value) INSIDE the thick bar:
      // Shows the RAW (latest) reading - unbounded, i.e. it may extend beyond
      // the average bar when the instantaneous value is higher
      // than the filtered average. Only the scale (10 A = 60 px) limits it.
      // Value = 0 => no bar (no phantom display without load).
      if (rawCurrent[ch] > 0) {
        int rawHeight = (int)((rawCurrent[ch] / 1000.0f) * maxHeight / 10.0f);
        if (rawHeight > maxHeight) rawHeight = maxHeight;
        if (rawHeight < 1) rawHeight = 1;
        display.fillRect(x + offsetx2 + 3, (barYPosition - rawHeight) + offsetY, 1, rawHeight, SSD1306_WHITE);
      }
    }

    // Total power (sum of all channels) at the bottom LEFT - the bottom
    // right is now used by the percentage display. 9 px line spacing ensures
    // that the lower line on the left stays clear.
    display.setCursor(offsetx1, 57 + offsetY);
    display.setTextSize(1);
    display.print(totalPower_W, 0);
    display.print(" W");

    // Active alarm: show elapsed alarm time in seconds
    if (alarmStart != 0) {
      display.print(" A");
      display.print((currentTime - alarmStart) / 1000UL);
      display.print("s");
    }

    // Percentage display at bottom RIGHT (former W position):
    // difference between max and min average as % of max,
    // e.g. "47 %". Without load (max <= 1 mA) => "--".
    // A negative minimum channel (current against normal direction) makes the
    // difference > 100 (e.g. "160 %") - fits without problems.
    display.setCursor(startX + offsetx2, 57 + offsetY);
    if (pctValid) {
      display.print(diffPct);
      display.print(" %");
    } else {
      display.print("--");
    }

    display.display();
  }
}
