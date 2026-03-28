// ============================================================
//  Nikam Engineering — CNC Controller Firmware
// ============================================================

// ------------------ PIN DEFINITIONS ------------------
#define PUL_X 2
#define DIR_X 5
#define PUL_Y 3
#define DIR_Y 6
#define PUL_Z 4
#define DIR_Z 7

#define JOY_X A0
#define JOY_Y A1
#define JOY_Z A2

// ------------------ PARAMETERS ------------------
#define DEADZONE   100
#define MAX_POINTS 80

// Speed: variable delay in microseconds (adjustable via SPEED command)
int stepDelay = 400;

// ------------------ POSITION ------------------
long posX = 0, posY = 0, posZ = 0;

// ------------------ PATH STORAGE ------------------
long pathX[MAX_POINTS], pathY[MAX_POINTS], pathZ[MAX_POINTS];
int  pointCount = 0;

// ------------------ HOLD FLAG ------------------
bool holdActive = false;

// ------------- STEP-BY-STEP EXECUTION (Mouse mode) -------------
int  currentSegment = 0;        // which segment we're on for mouse stepping
bool stepModeActive = false;    // whether mouse-step mode is active
int  interpMode     = 0;        // 0 = spline, 1 = linear (set by STEP_MODE cmd)

// ====================================================
void setup() {
  Serial.begin(115200);

  pinMode(PUL_X, OUTPUT); pinMode(DIR_X, OUTPUT);
  pinMode(PUL_Y, OUTPUT); pinMode(DIR_Y, OUTPUT);
  pinMode(PUL_Z, OUTPUT); pinMode(DIR_Z, OUTPUT);

  Serial.println("Nikam Engineering Ready");
}

// ====================================================
void loop() {
  if (!holdActive) {
    jogAxis(JOY_X, PUL_X, DIR_X, posX);
    jogAxis(JOY_Y, PUL_Y, DIR_Y, posY);
    jogAxis(JOY_Z, PUL_Z, DIR_Z, posZ);
  }

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    handleCommand(cmd);
  }
}

// ====================================================
//  COMMAND DISPATCHER
// ====================================================
void handleCommand(String cmd) {

  // ---- STATUS: real-time position poll ----
  if (cmd == "STATUS") {
    Serial.print("POS:");
    Serial.print(posX); Serial.print(",");
    Serial.print(posY); Serial.print(",");
    Serial.println(posZ);
    return;
  }

  // ---- SPEED <1-100> ----
  if (cmd.startsWith("SPEED ")) {
    int val = cmd.substring(6).toInt();
    if (val < 1)   val = 1;
    if (val > 100)  val = 100;
    // Map 1..100 → 2000..100 µs (higher value = slower)
    stepDelay = map(val, 1, 100, 2000, 100);
    Serial.print("SPEED_SET ");
    Serial.println(val);
    return;
  }

  // ---- FEED HOLD / RESUME ----
  if (cmd == "HOLD") {
    holdActive = true;
    Serial.println("ok");
    return;
  }
  if (cmd == "RESUME") {
    holdActive = false;
    Serial.println("ok");
    return;
  }

  // ---- SAVE current position as waypoint ----
  if (cmd == "SAVE") {
    savePoint();
    return;
  }

  // ---- RUN saved path (spline — needs 4+ points) ----
  if (cmd == "RUN") {
    runPath();
    return;
  }

  // ---- RUN_LINEAR saved path (point-to-point — needs 2+ points) ----
  if (cmd == "RUN_LINEAR") {
    runLinearPath();
    return;
  }

  // ---- RUN_REV / RUN_LINEAR_REV — reverse execution ----
  if (cmd == "RUN_REV") {
    runPathReverse();
    return;
  }
  if (cmd == "RUN_LINEAR_REV") {
    runLinearPathReverse();
    return;
  }

  // ---- CANCEL — exit from HOLD/RUN loop ----
  if (cmd == "CANCEL") {
    holdActive = false;
    Serial.println("ok");
    return;
  }

  // ---- STEP_FWD / STEP_REV — mouse single-segment stepping ----
  if (cmd == "STEP_FWD") {
    stepForward();
    return;
  }
  if (cmd == "STEP_REV") {
    stepReverse();
    return;
  }

  // ---- STEP_MODE_LINEAR / STEP_MODE_SPLINE — set mouse-step interp ----
  if (cmd == "STEP_MODE_LINEAR") {
    interpMode = 1;
    currentSegment = 0;
    Serial.println("ok");
    return;
  }
  if (cmd == "STEP_MODE_SPLINE") {
    interpMode = 0;
    currentSegment = 0;
    Serial.println("ok");
    return;
  }

  // ---- STEP_RESET — reset segment counter ----
  if (cmd == "STEP_RESET") {
    currentSegment = 0;
    Serial.println("ok");
    return;
  }

  // ---- CLEAR all waypoints ----
  if (cmd == "CLEAR") {
    pointCount = 0;
    currentSegment = 0;
    Serial.println("CLEARED");
    return;
  }

  // ---- LIST waypoints ----
  if (cmd == "LIST") {
    listPoints();
    Serial.println("ok");
    return;
  }

  // ---- JOGGING: "JOG X+ 10" / "JOG Y- 50" etc. ----
  if (cmd.startsWith("JOG ")) {
    handleJog(cmd.substring(4));
    return;
  }

  // ---- ZERO axes ----
  if (cmd == "ZERO_X")   { posX = 0; Serial.println("ok"); return; }
  if (cmd == "ZERO_Y")   { posY = 0; Serial.println("ok"); return; }
  if (cmd == "ZERO_Z")   { posZ = 0; Serial.println("ok"); return; }
  if (cmd == "ZERO_ALL") { posX = posY = posZ = 0; Serial.println("ok"); return; }
}

// ====================================================
//  JOG HANDLER  ("X+ 10", "Z- 5", …)
// ====================================================
void handleJog(String args) {
  if (args.length() < 4) { Serial.println("ok"); return; }

  char axis = args.charAt(0);
  char dir  = args.charAt(1);
  long steps = args.substring(3).toInt();
  if (steps <= 0) steps = 1;
  if (dir == '-') steps = -steps;

  for (long i = 0; i < abs(steps); i++) {
    if (axis == 'X') stepAxis(PUL_X, DIR_X, posX, steps > 0 ? 1 : -1);
    else if (axis == 'Y') stepAxis(PUL_Y, DIR_Y, posY, steps > 0 ? 1 : -1);
    else if (axis == 'Z') stepAxis(PUL_Z, DIR_Z, posZ, steps > 0 ? 1 : -1);
    delayMicroseconds(stepDelay);
  }
  Serial.println("ok");
}

// ====================================================
//  SAVE / LIST
// ====================================================
void savePoint() {
  if (pointCount < MAX_POINTS) {
    pathX[pointCount] = posX;
    pathY[pointCount] = posY;
    pathZ[pointCount] = posZ;
    Serial.print("Saved: ");
    Serial.print(posX); Serial.print(", ");
    Serial.print(posY); Serial.print(", ");
    Serial.println(posZ);
    pointCount++;
  }
}

void listPoints() {
  for (int i = 0; i < pointCount; i++) {
    Serial.print(i); Serial.print(": ");
    Serial.print(pathX[i]); Serial.print(", ");
    Serial.print(pathY[i]); Serial.print(", ");
    Serial.println(pathZ[i]);
  }
}

// ====================================================
//  SPLINE INTERPOLATION
// ====================================================
float spline(float p0,float p1,float p2,float p3,float t){
  return 0.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t*t*t);
}

// ====================================================
//  RUN PATH — SPLINE (needs 4+ points)
// ====================================================
void runPath() {
  if (pointCount < 4) { Serial.println("Need 4 points"); return; }
  Serial.println("RUNNING PATH");
  for (int i = -1; i < pointCount - 2; i++) {
    long x0=(i<0)?pathX[0]:pathX[i], y0=(i<0)?pathY[0]:pathY[i], z0=(i<0)?pathZ[0]:pathZ[i];
    long x1=pathX[i+1], y1=pathY[i+1], z1=pathZ[i+1];
    long x2=pathX[i+2], y2=pathY[i+2], z2=pathZ[i+2];
    long x3=(i+3>=pointCount)?pathX[pointCount-1]:pathX[i+3];
    long y3=(i+3>=pointCount)?pathY[pointCount-1]:pathY[i+3];
    long z3=(i+3>=pointCount)?pathZ[pointCount-1]:pathZ[i+3];
    followSpline(x0,y0,z0,x1,y1,z1,x2,y2,z2,x3,y3,z3);

    if (Serial.available()) {
      String mid = Serial.readStringUntil('\n');
      mid.trim();
      if (mid == "HOLD") holdActive = true;
      while (holdActive) {
        if (Serial.available()) {
          String s = Serial.readStringUntil('\n');
          s.trim();
          if (s == "RESUME") holdActive = false;
          if (s == "CANCEL") { holdActive = false; Serial.println("DONE"); return; }
        }
        delay(50);
      }
    }
  }
  Serial.println("DONE");
}

void runPathReverse() {
  if (pointCount < 4) { Serial.println("Need 4 points"); return; }
  Serial.println("RUNNING PATH");
  for (int i = pointCount - 3; i >= -1; i--) {
    long x0=(i<0)?pathX[0]:pathX[i], y0=(i<0)?pathY[0]:pathY[i], z0=(i<0)?pathZ[0]:pathZ[i];
    long x1=pathX[i+1], y1=pathY[i+1], z1=pathZ[i+1];
    long x2=pathX[i+2], y2=pathY[i+2], z2=pathZ[i+2];
    long x3=(i+3>=pointCount)?pathX[pointCount-1]:pathX[i+3];
    long y3=(i+3>=pointCount)?pathY[pointCount-1]:pathY[i+3];
    long z3=(i+3>=pointCount)?pathZ[pointCount-1]:pathZ[i+3];
    followSplineReverse(x0,y0,z0,x1,y1,z1,x2,y2,z2,x3,y3,z3);

    if (Serial.available()) {
      String msg = Serial.readStringUntil('\n');
      msg.trim();
      if (msg == "HOLD") holdActive = true;
      while (holdActive) {
        if (Serial.available()) {
          String s = Serial.readStringUntil('\n');
          s.trim();
          if (s == "RESUME") holdActive = false;
          if (s == "CANCEL") { holdActive = false; Serial.println("DONE"); return; }
        }
        delay(50);
      }
    }
  }
  Serial.println("DONE");
}

void followSpline(long x0,long y0,long z0,long x1,long y1,long z1,
                  long x2,long y2,long z2,long x3,long y3,long z3){
  for (float t=0;t<=1.0;t+=0.05) {
    moveLinear((long)spline(x0,x1,x2,x3,t),
               (long)spline(y0,y1,y2,y3,t),
               (long)spline(z0,z1,z2,z3,t));
  }
}

void followSplineReverse(long x0,long y0,long z0,long x1,long y1,long z1,
                         long x2,long y2,long z2,long x3,long y3,long z3){
  for (float t=1.0;t>=0;t-=0.05) {
    moveLinear((long)spline(x0,x1,x2,x3,t),
               (long)spline(y0,y1,y2,y3,t),
               (long)spline(z0,z1,z2,z3,t));
  }
}

// ====================================================
//  RUN LINEAR PATH — POINT-TO-POINT (needs 2+ points)
// ====================================================
void runLinearPath() {
  if (pointCount < 2) { Serial.println("Need 2 points"); return; }
  Serial.println("RUNNING PATH");
  for (int i = 0; i < pointCount; i++) {
    moveLinear(pathX[i], pathY[i], pathZ[i]);

    if (Serial.available()) {
      String mid = Serial.readStringUntil('\n');
      mid.trim();
      if (mid == "HOLD") holdActive = true;
      while (holdActive) {
        if (Serial.available()) {
          String s = Serial.readStringUntil('\n');
          s.trim();
          if (s == "RESUME") holdActive = false;
          if (s == "CANCEL") { holdActive = false; Serial.println("DONE"); return; }
        }
        delay(50);
      }
    }
  }
  Serial.println("DONE");
}

void runLinearPathReverse() {
  if (pointCount < 2) { Serial.println("Need 2 points"); return; }
  Serial.println("RUNNING PATH");
  for (int i = pointCount - 1; i >= 0; i--) {
    moveLinear(pathX[i], pathY[i], pathZ[i]);

    if (Serial.available()) {
      String msg = Serial.readStringUntil('\n');
      msg.trim();
      if (msg == "HOLD") holdActive = true;
      while (holdActive) {
        if (Serial.available()) {
          String s = Serial.readStringUntil('\n');
          s.trim();
          if (s == "RESUME") holdActive = false;
          if (s == "CANCEL") { holdActive = false; Serial.println("DONE"); return; }
        }
        delay(50);
      }
    }
  }
  Serial.println("DONE");
}

// ====================================================
//  STEP FORWARD / REVERSE (mouse-driven, one segment)
// ====================================================
void stepForward() {
  if (interpMode == 1) {
    // Linear: step to the next waypoint
    if (currentSegment >= pointCount) {
      Serial.println("END"); return;
    }
    moveLinear(pathX[currentSegment], pathY[currentSegment], pathZ[currentSegment]);
    currentSegment++;
    Serial.print("SEG ");
    Serial.println(currentSegment);
  } else {
    // Spline: step one spline segment forward
    int maxSeg = pointCount - 2;  // total spline segments (i from -1 to pointCount-3)
    int i = currentSegment - 1;   // i ranges from -1..pointCount-3
    if (currentSegment >= maxSeg + 1) {
      Serial.println("END"); return;
    }
    if (pointCount < 4) { Serial.println("Need 4 points"); return; }
    long x0=(i<0)?pathX[0]:pathX[i], y0=(i<0)?pathY[0]:pathY[i], z0=(i<0)?pathZ[0]:pathZ[i];
    long x1=pathX[i+1], y1=pathY[i+1], z1=pathZ[i+1];
    long x2=pathX[i+2], y2=pathY[i+2], z2=pathZ[i+2];
    long x3=(i+3>=pointCount)?pathX[pointCount-1]:pathX[i+3];
    long y3=(i+3>=pointCount)?pathY[pointCount-1]:pathY[i+3];
    long z3=(i+3>=pointCount)?pathZ[pointCount-1]:pathZ[i+3];
    followSpline(x0,y0,z0,x1,y1,z1,x2,y2,z2,x3,y3,z3);
    currentSegment++;
    Serial.print("SEG ");
    Serial.println(currentSegment);
  }
}

void stepReverse() {
  if (currentSegment <= 0) {
    Serial.println("START"); return;
  }
  currentSegment--;

  if (interpMode == 1) {
    // Linear: move to previous waypoint (or first point if seg 0)
    int idx = (currentSegment > 0) ? currentSegment - 1 : 0;
    moveLinear(pathX[idx], pathY[idx], pathZ[idx]);
    Serial.print("SEG ");
    Serial.println(currentSegment);
  } else {
    // Spline: replay the previous spline segment in reverse
    //   (move back to the start position of currentSegment)
    if (pointCount < 4) { Serial.println("Need 4 points"); return; }
    int i = currentSegment - 1;
    long target_x = (i < 0) ? pathX[0] : pathX[i];
    long target_y = (i < 0) ? pathY[0] : pathY[i];
    long target_z = (i < 0) ? pathZ[0] : pathZ[i];
    // Move linearly to the start of the segment
    moveLinear(target_x, target_y, target_z);
    Serial.print("SEG ");
    Serial.println(currentSegment);
  }
}

// ====================================================
//  MOTION PRIMITIVES
// ====================================================
void moveLinear(long tx,long ty,long tz){
  long dx=abs(tx-posX), dy=abs(ty-posY), dz=abs(tz-posZ);
  long sx=(tx>posX)?1:-1, sy=(ty>posY)?1:-1, sz=(tz>posZ)?1:-1;
  long maxS=max(dx,max(dy,dz)), eX=0,eY=0,eZ=0;
  for (long i=0;i<maxS;i++){
    eX+=dx; if(eX>=maxS){stepAxis(PUL_X,DIR_X,posX,sx);eX-=maxS;}
    eY+=dy; if(eY>=maxS){stepAxis(PUL_Y,DIR_Y,posY,sy);eY-=maxS;}
    eZ+=dz; if(eZ>=maxS){stepAxis(PUL_Z,DIR_Z,posZ,sz);eZ-=maxS;}
    delayMicroseconds(stepDelay);
  }
}

void stepAxis(int pulPin,int dirPin,long &pos,int dir){
  digitalWrite(dirPin,dir>0?HIGH:LOW);
  digitalWrite(pulPin,HIGH); delayMicroseconds(3);
  digitalWrite(pulPin,LOW);
  pos+=dir;
}

void jogAxis(int joyPin,int pulPin,int dirPin,long &pos){
  int diff=analogRead(joyPin)-512;
  if(abs(diff)<DEADZONE) return;
  digitalWrite(dirPin,diff>0?HIGH:LOW);
  digitalWrite(pulPin,HIGH); delayMicroseconds(3);
  digitalWrite(pulPin,LOW);
  pos+=(diff>0)?1:-1;
  delayMicroseconds(map(abs(diff),0,512,2000,300));
}
