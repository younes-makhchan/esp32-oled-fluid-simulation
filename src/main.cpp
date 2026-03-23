  /*
  * ============================================================
  *  FLUID PARTICLE SIMULATION — ESP32 + SSD1306 OLED + MPU6050
  * ============================================================
  *
  *  Simulates N small particles that behave like a liquid.
  *  Gravity direction is read live from the MPU-6050 accelerometer,
  *  so tilting the board makes the "fluid" slosh accordingly.
  *
  *  HARDWARE
  *  --------
  *  ESP32 DevKit         (any standard 38-pin board)
  *  SSD1306 OLED 128×64  I2C address 0x3C
  *  MPU-6050             I2C address 0x68
  *
  *  WIRING  (both devices share the same I2C bus)
  *  -------
  *  MPU-6050  VCC  → 3.3 V
  *  MPU-6050  GND  → GND
  *  MPU-6050  SDA  → GPIO 21
  *  MPU-6050  SCL  → GPIO 22
  *  MPU-6050  AD0  → GND  (keeps I2C address at 0x68)
  *
  *  OLED      VCC  → 3.3 V
  *  OLED      GND  → GND
  *  OLED      SDA  → GPIO 21
  *  OLED      SCL  → GPIO 22
  *
  *  LIBRARIES (install via Arduino Library Manager)
  *  ---------
  *  • Adafruit SSD1306        (search "Adafruit SSD1306")
  *  • Adafruit GFX Library    (pulled in automatically)
  *  • Adafruit MPU6050        (search "Adafruit MPU6050")
  *  • Adafruit Unified Sensor (search "Adafruit Unified Sensor")
  *  • Adafruit BusIO          (search "Adafruit BusIO")
  *
  *  TUNING PARAMETERS  (scroll down to the #define block)
  *  -----------------
  *  NUM_PARTICLES   — more = denser fluid, but slower
  *  GRAVITY_SCALE   — how strongly the tilt pulls particles
  *  DAMPING         — 0.0 = no friction, 1.0 = full stop instantly
  *  COLLISION_RESP  — bounciness of particle–particle collisions
  *  WALL_BOUNCE     — energy kept after hitting a wall (0–1)
  * ============================================================
  */

  #include <Wire.h>
  #include <Adafruit_GFX.h>
  #include <Adafruit_SSD1306.h>
  #include <Adafruit_MPU6050.h>
  #include <Adafruit_Sensor.h>

  // ── Display ──────────────────────────────────────────────────
  #define SCREEN_WIDTH   128
  #define SCREEN_HEIGHT   64
  #define OLED_RESET      -1          // no reset pin
  #define OLED_ADDRESS  0x3C

  Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

  // ── IMU ───────────────────────────────────────────────────────
  Adafruit_MPU6050 mpu;

  // ── Simulation parameters ────────────────────────────────────
  #define NUM_PARTICLES   150          // number of fluid particles
  #define GRAVITY_SCALE    0.5f      // accelerometer → pixel/frame² scale
  #define DAMPING          0.01f      // velocity lost per frame (0 = frictionless)
  #define COLLISION_RESP   0.4f       // particle–particle repulsion strength
  #define WALL_BOUNCE      0.5f       // speed kept after wall collision (0–1)
  #define PARTICLE_RADIUS  2.0f       // visual + collision radius (pixels)
  #define PARTICLE_DIAM   (PARTICLE_RADIUS * 2.0f)
  #define MAX_SPEED        9.2f       // velocity clamped to this value
  #define INVERT_X         false   // true  → flip left/right tilt
  #define INVERT_Y         true   // true  → flip forward/back tilt
  // Working area (leave 1-pixel margin for the border)
  #define X_MIN  (PARTICLE_RADIUS + 1.0f)
  #define X_MAX  (SCREEN_WIDTH  - PARTICLE_RADIUS - 2.0f)
  #define Y_MIN  (PARTICLE_RADIUS + 1.0f)
  #define Y_MAX  (SCREEN_HEIGHT - PARTICLE_RADIUS - 2.0f)

  // ── Particle struct ───────────────────────────────────────────
  struct Particle {
    float x, y;       // position (sub-pixel)
    float vx, vy;     // velocity
    float r;          // individual radius
  };

  Particle particles[NUM_PARTICLES];

  // ── Gravity vector (updated from MPU-6050 each frame) ────────
  float gx = 0.0f;   // horizontal gravity component  (+ = right)
  float gy = 0.5f;   // vertical gravity component    (+ = down)

  // ── Low-pass filter state ─────────────────────────────────────
  float filtAx = 0.0f, filtAy = 0.0f;
  const float LPF_ALPHA = 0.15f;   // smoothing factor (0 = frozen, 1 = raw)

  // ─────────────────────────────────────────────────────────────
  //  Helper: clamp a float
  // ─────────────────────────────────────────────────────────────
  inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  // ─────────────────────────────────────────────────────────────
  //  Scatter particles randomly across the screen at startup
  // ─────────────────────────────────────────────────────────────
  void initParticles() {
    float centerX = (float)SCREEN_WIDTH / 2.0f;
    float centerY = (float)SCREEN_HEIGHT / 2.0f;
    float ringRadius = 20.0f;
    
    for (int i = 0; i < NUM_PARTICLES; i++) {
      // Initialize in a perfect circle (ring)
      float angle = (float)i * 2.0f * 3.14159f / (float)NUM_PARTICLES;
      particles[i].x  = centerX + cosf(angle) * ringRadius;
      particles[i].y  = centerY + sinf(angle) * ringRadius;
      particles[i].vx = 0.0f;
      particles[i].vy = 0.0f;

      // Varied radius: 70% are 3.0, 30% are smaller (1.0, 1.5, or 2.0)
      int rv = random(100);
      if (rv < 70)      particles[i].r = 3.0f;
      else if (rv < 80) particles[i].r = 1.0f;
      else if (rv < 90) particles[i].r = 1.5f;
      else              particles[i].r = 2.0f;
    }
  }

  // ─────────────────────────────────────────────────────────────
  //  Read MPU-6050 and update gravity vector (with LPF)
  // ─────────────────────────────────────────────────────────────
  void updateGravity() {
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);

    // accel.acceleration gives m/s² for each axis.
    // When flat, X≈0, Y≈0, Z≈-9.8.
    // When tilted right: X increases. When tilted forward: Y increases.
    // We map X → horizontal gravity, Y → vertical gravity.
    float rawX =  accel.acceleration.x;  // tilt left/right
    float rawY = -accel.acceleration.y;  // tilt forward/backward (inverted for screen)

    // Low-pass filter to smooth sensor noise
    filtAx = filtAx + LPF_ALPHA * (rawX - filtAx);
    filtAy = filtAy + LPF_ALPHA * (rawY - filtAy);
    gx = filtAy * GRAVITY_SCALE * (INVERT_X ? -1.0f : 1.0f);
    gy = filtAx * GRAVITY_SCALE * (INVERT_Y ? -1.0f : 1.0f);
  }

  // ─────────────────────────────────────────────────────────────
  //  Physics step
  // ─────────────────────────────────────────────────────────────
  void updateParticles() {
    // 1. Apply gravity + damping, integrate position
    for (int i = 0; i < NUM_PARTICLES; i++) {
      particles[i].vx += gx;
      particles[i].vy += gy;

      // Friction / viscosity
      particles[i].vx *= (1.0f - DAMPING);
      particles[i].vy *= (1.0f - DAMPING);

      // Clamp speed
      float speed = sqrtf(particles[i].vx * particles[i].vx +
                          particles[i].vy * particles[i].vy);
      if (speed > MAX_SPEED) {
        float inv = MAX_SPEED / speed;
        particles[i].vx *= inv;
        particles[i].vy *= inv;
      }

      particles[i].x += particles[i].vx;
      particles[i].y += particles[i].vy;

      // 2. Wall collisions (using individual radius for accuracy)
      float boundL = particles[i].r + 1.0f;
      float boundR = SCREEN_WIDTH - particles[i].r - 2.0f;
      float boundT = particles[i].r + 1.0f;
      float boundB = SCREEN_HEIGHT - particles[i].r - 2.0f;

      if (particles[i].x < boundL) {
        particles[i].x  =  boundL;
        particles[i].vx = -particles[i].vx * WALL_BOUNCE;
      }
      if (particles[i].x > boundR) {
        particles[i].x  =  boundR;
        particles[i].vx = -particles[i].vx * WALL_BOUNCE;
      }
      if (particles[i].y < boundT) {
        particles[i].y  =  boundT;
        particles[i].vy = -particles[i].vy * WALL_BOUNCE;
      }
      if (particles[i].y > boundB) {
        particles[i].y  =  boundB;
        particles[i].vy = -particles[i].vy * WALL_BOUNCE;
      }
    }

    // 3. Particle–particle collision (simple repulsion)
    //    O(N²) — fine for NUM_PARTICLES ≤ ~60 on ESP32
    for (int i = 0; i < NUM_PARTICLES - 1; i++) {
      for (int j = i + 1; j < NUM_PARTICLES; j++) {
        float dx = particles[j].x - particles[i].x;
        float dy = particles[j].y - particles[i].y;
        float dist2 = dx * dx + dy * dy;
        float minDist = particles[i].r + particles[j].r;

        if (dist2 < minDist * minDist && dist2 > 0.0001f) {
          float dist = sqrtf(dist2);
          float nx = dx / dist;
          float ny = dy / dist;

          // Push the two particles apart equally
          float overlap  = (minDist - dist) * 0.5f;
          float pushX = nx * overlap * COLLISION_RESP;
          float pushY = ny * overlap * COLLISION_RESP;

          // Dynamic bounds based on per-particle radius
          float bLi = particles[i].r + 1.0f, bRi = SCREEN_WIDTH - particles[i].r - 2.0f;
          float bTi = particles[i].r + 1.0f, bBi = SCREEN_HEIGHT - particles[i].r - 2.0f;
          float bLj = particles[j].r + 1.0f, bRj = SCREEN_WIDTH - particles[j].r - 2.0f;
          float bTj = particles[j].r + 1.0f, bBj = SCREEN_HEIGHT - particles[j].r - 2.0f;

          particles[i].x = clampf(particles[i].x - pushX, bLi, bRi);
          particles[i].y = clampf(particles[i].y - pushY, bTi, bBi);
          particles[j].x = clampf(particles[j].x + pushX, bLj, bRj);
          particles[j].y = clampf(particles[j].y + pushY, bTj, bBj);

          // Exchange velocity components along the collision normal (elastic-ish)
          float dvx = particles[i].vx - particles[j].vx;
          float dvy = particles[i].vy - particles[j].vy;
          float dot  = dvx * nx + dvy * ny;
          if (dot > 0) {              // only resolve if approaching
            float impulse = dot * COLLISION_RESP;
            particles[i].vx -= impulse * nx;
            particles[i].vy -= impulse * ny;
            particles[j].vx += impulse * nx;
            particles[j].vy += impulse * ny;
          }
        }
      }
    }
  }

  // ─────────────────────────────────────────────────────────────
  //  Draw everything to the OLED
  // ─────────────────────────────────────────────────────────────
  void drawFrame() {
    display.clearDisplay();

    // Border rectangle
    display.drawRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, SSD1306_WHITE);

    // Particles: each rendered as a small filled circle
    for (int i = 0; i < NUM_PARTICLES; i++) {
      int px = (int)(particles[i].x + 0.5f);
      int py = (int)(particles[i].y + 0.5f);
      int r = (int)particles[i].r;
 
      display.fillCircle(px, py, r, SSD1306_WHITE);

      // Add a soft "glow" halo (sparse dithered pixels)
      if (r > 0) {
        if (random(2) == 0) display.drawPixel(px + r + 1, py, SSD1306_WHITE);
        if (random(2) == 0) display.drawPixel(px - r - 1, py, SSD1306_WHITE);
        if (random(2) == 0) display.drawPixel(px, py + r + 1, SSD1306_WHITE);
        if (random(2) == 0) display.drawPixel(px, py - r - 1, SSD1306_WHITE);
      }
    }

    display.display();
  }

  // ─────────────────────────────────────────────────────────────
  //  SETUP
  // ─────────────────────────────────────────────────────────────
  void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);   // SDA=21, SCL=22 (ESP32 default I2C pins)
    // ── OLED init ────────────────────────────────────────────
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
      Serial.println(F("SSD1306 init failed — check wiring!"));
      for (;;) delay(100);
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(10, 24);
    display.println(F("  Fluid Sim v1.0"));
    display.setCursor(10, 36);
    display.println(F("  Tilt to slosh!"));
    display.display();
    delay(1500);

    // ── MPU-6050 init ─────────────────────────────────────────
    if (!mpu.begin()) {
      Serial.println(F("MPU-6050 init failed — check wiring!"));
      display.clearDisplay();
      display.setCursor(0, 20);
      display.println(F("MPU6050 not found!"));
      display.println(F("Check wiring & reset"));
      display.display();
      for (;;) delay(100);
    }

    // Sensor ranges — ±2 G is plenty for tilt detection
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);  // hardware low-pass at 21 Hz

    Serial.println(F("MPU-6050 OK"));
    Serial.println(F("Starting fluid simulation..."));
 
    initParticles();
    drawFrame();
    delay(2000); // 2-second pause to show the "Starting Ring"
  }

  // ─────────────────────────────────────────────────────────────
  //  LOOP
  // ─────────────────────────────────────────────────────────────
  void loop() {
    updateGravity();      // read IMU → update gx, gy
    updateParticles();    // physics step
    drawFrame();          // render to OLED

    // A small yield prevents the watchdog from triggering on heavy loops
    yield();
  }