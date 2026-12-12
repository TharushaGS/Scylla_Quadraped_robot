#include "ManualHome.h"
#include "Console.h"
#include "RobotConfig.h"
#include "RobotState.h"
#include "Kinematics.h"
#include "Motion.h"
#include "ServoDriver.h"
#include "SerialCommands.h"
#include <string.h>

namespace ManualHome {
namespace {
bool editMode=false, savedValid=false, locked=false, uploading=false;
uint8_t uploadOwner=0, loadedRows=0;
float draft[4][3]={}, saved[4][3]={}, staged[4][3]={};
const char *const letters[3]={"C","F","T"};

bool valid(int leg, int joint, float angle) {
  return isfinite(angle) && angle>=servo_min_angle[leg][joint] &&
         angle<=servo_max_angle[leg][joint];
}
int legIndex(const char *word) {
  for(int i=0;i<4;++i) if(!strcmp(word,leg_name[i])) return i;
  return -1;
}
int jointIndex(const char *word) {
  for(int i=0;i<3;++i) if(!strcmp(word,letters[i])) return i;
  return -1;
}
void error(const char *message) { Console.print("CAL ERROR "); Console.println(message); }
void config() {
  Console.print("POSE CONFIG 1 "); Console.print(PCA_OSCILLATOR_HZ);
  Console.print(' '); Console.print(SERVO_MIN_US); Console.print(' '); Console.print(SERVO_MAX_US);
  Console.print(' '); Console.println(SERVO_FREQUENCY_HZ,2);
}
void jointStatus(int leg, int joint) {
  bool on=ServoDriver::legEnabled(leg,joint);
  Console.print("POSE JOINT "); Console.print(leg_name[leg]); Console.print(' ');
  Console.print(letters[joint]); Console.print(' ');
  Console.print(on ? last_angle[leg][joint] : draft[leg][joint],2);
  Console.print(' '); Console.println(on ? 1 : 0);
}
void exportSaved() {
  config();
  Console.print("POSE SAVED");
  for(int l=0;l<4;++l) for(int j=0;j<3;++j) {
    // Retain float precision across a PC save/reload, including half-degree boundaries.
    Console.print(' '); Console.print(saved[l][j],7);
  }
  Console.println();
}
bool waitResponsive(uint32_t ms) {
  uint32_t start=millis();
  do {
    read_serial();
    if(abort_motion || !service_hardware()) return false;
    delay(1);
  } while(uint32_t(millis()-start)<ms);
  return true;
}
bool moveJoint(int leg,int joint,float target) {
  // An unpowered servo has unknown position; its first command cannot be ramped.
  float current=ServoDriver::legEnabled(leg,joint) ? last_angle[leg][joint] : target;
  do {
    read_serial();
    if(abort_motion || !service_hardware()) return false;
    float delta=target-current;
    current += fmaxf(-1.0f,fminf(1.0f,delta));
    if(!ServoDriver::activateNext(leg,joint,current)) {
      motion_fault(ServoDriver::error()); return false;
    }
    last_angle[leg][joint]=draft[leg][joint]=current;
    if(!waitResponsive(20)) return false;
  } while(fabsf(target-current)>0.001f);
  return true;
}
}

void reset() {
  editMode=savedValid=locked=uploading=false; loadedRows=0;
  for(int l=0;l<4;++l) for(int j=0;j<3;++j) draft[l][j]=90;
}
void cancel() { editMode=false; uploading=false; loadedRows=0; }
bool editing() { return editMode; }
bool hasSaved() { return savedValid; }
bool gaitLocked() { return locked; }

void status() {
  config();
  Console.print("POSE STATE "); Console.print(editMode ? "EDIT" : (locked ? "LOCKED" : "ORIGINAL"));
  Console.print(' '); Console.println(savedValid ? 1 : 0);
  Console.print("POSE GAIT ");
  Console.println(robot_initialized && !abort_motion ? "READY" : (locked ? "LOCKED" : "HOME_REQUIRED"));
  for(int l=0;l<4;++l) for(int j=0;j<3;++j) jointStatus(l,j);
  if(savedValid) exportSaved();
}

void activate(uint32_t interval_ms) {
  if(!savedValid) return;
  editMode=false; uploading=false; loadedRows=0;
  locked=true; robot_initialized=false; abort_motion=false; preview_failed=false;
  Console.println("Custom HOME: support body; gripper releases. Sequential activation.");
  if(!ServoDriver::begin()) { motion_fault(ServoDriver::error()); return; }
  for(int l=0;l<4;++l) for(int j=0;j<3;++j) {
    if(!moveJoint(l,j,saved[l][j]) || !waitResponsive(interval_ms)) return;
    jointStatus(l,j);
  }
  locked = !adopt_calibrated_home(saved);
  Console.println(locked
    ? "Custom HOME commanded. Different from calibrated reference; gaits remain locked."
    : "Custom HOME commanded. Matches calibrated reference; gaits ready.");
  status();
}

bool command(int n,char *w[],uint8_t source) {
  if(strcmp(w[0],"CAL")) return false;
  if(n==2 && !strcmp(w[1],"STATUS")) { status(); return true; }
  if(n==2 && !strcmp(w[1],"BEGIN")) {
    if(!ServoDriver::ready()) {
      // Recovery must not require activating the old HOME the user is correcting.
      if(!ServoDriver::begin()) { error("Driver not ready. Check wiring/power before retrying CAL BEGIN."); return true; }
    }
    float sites[4][3], defaults[4][3];
    home_sites(sites);
    abort_motion=false; preview_failed=false;
    if(!pose_angles(sites,defaults)) { error("Calibrated default pose invalid."); return true; }
    for(int l=0;l<4;++l) for(int j=0;j<3;++j)
      draft[l][j]=ServoDriver::legEnabled(l,j) ? last_angle[l][j] : (savedValid?saved[l][j]:defaults[l][j]);
    editMode=locked=true; robot_initialized=false; uploading=false;
    Console.println("CAL ACK BEGIN");
    Console.println("Calibration active; no movement. Apply enables ONE joint and retains others. Support body.");
    status(); return true;
  }
  if(n==5 && (!strcmp(w[1],"MOVE") || !strcmp(w[1],"STEP"))) {
    if(!editMode || abort_motion) { error("Send CAL BEGIN before adjusting."); return true; }
    int l=legIndex(w[2]), j=jointIndex(w[3]); float value;
    if(l<0 || j<0 || !parse_number(w[4],value)) { error("Use CAL MOVE/STEP FL C <degrees>."); return true; }
    if(!strcmp(w[1],"STEP")) {
      if(!ServoDriver::legEnabled(l,j) || fabsf(value)>5 || value==0) {
        error("STEP needs an active joint and a nonzero increment within +/-5 degrees."); return true;
      }
      value+=last_angle[l][j];
    }
    if(!valid(l,j,value)) { error("Outside configured joint limits (currently 10..170)."); return true; }
    uploading=false; busy=true;
    bool ok=moveJoint(l,j,value);
    busy=false;
    jointStatus(l,j);
    Console.println(ok ? "CAL ACK MOVE" : "CAL ERROR Move interrupted or driver failed.");
    return true;
  }
  if(n==2 && !strcmp(w[1],"SAVE")) {
    if(!editMode || abort_motion) { error("Enter CAL BEGIN and adjust first."); return true; }
    if(!service_hardware()) { error("Driver fault; pose not saved."); return true; }
    for(int l=0;l<4;++l) for(int j=0;j<3;++j)
      if(!ServoDriver::legEnabled(l,j) || !valid(l,j,last_angle[l][j])) {
        error("All twelve joints must be enabled before saving."); return true;
      }
    memcpy(saved,last_angle,sizeof(saved)); savedValid=locked=true; robot_initialized=false;
    exportSaved(); Console.println("CAL ACK SAVE");
    Console.println("Custom HOME saved in robot RAM. Console saves a PC file; reload it after robot reset.");
    return true;
  }
  if(n==2 && !strcmp(w[1],"HOME")) {
    // The panel must never fall back to original HOME after an unnoticed reset.
    if(!savedValid) { error("No custom HOME in robot RAM. Load the saved file first."); return true; }
    busy=true; activate(500); busy=false; return true;
  }
  if(n==2 && !strcmp(w[1],"UPLOAD")) {
    uploading=true; uploadOwner=source; loadedRows=0;
    Console.println("CAL ACK UPLOAD"); return true;
  }
  if(n==6 && !strcmp(w[1],"LOAD")) {
    if(!uploading || source!=uploadOwner) { error("Start CAL UPLOAD from this connection."); return true; }
    int l=legIndex(w[2]); float row[3];
    if(l<0) { uploading=false; error("Invalid leg."); return true; }
    for(int j=0;j<3;++j) if(!parse_number(w[j+3],row[j]) || !valid(l,j,row[j])) {
      uploading=false; error("Invalid saved angle; upload cancelled."); return true;
    }
    memcpy(staged[l],row,sizeof(row)); loadedRows|=(1<<l);
    Console.print("CAL ACK LOAD "); Console.println(leg_name[l]); return true;
  }
  if(n==2 && !strcmp(w[1],"COMMIT")) {
    if(!uploading || source!=uploadOwner || loadedRows!=15) { error("Incomplete upload; saved HOME unchanged."); return true; }
    memcpy(saved,staged,sizeof(saved)); savedValid=locked=true; robot_initialized=false;
    uploading=false; editMode=false;
    exportSaved(); Console.println("CAL ACK COMMIT");
    Console.println("Custom HOME loaded without movement. Send HOMESEQ to activate."); return true;
  }
  if(n==2 && (!strcmp(w[1],"DEFAULT") || !strcmp(w[1],"ORIGINAL"))) {
    cancel(); savedValid=false; locked=false; robot_initialized=false;
    Console.print("CAL ACK "); Console.println(w[1]);
    Console.println("Calibrated default HOME selected without movement. HOME needed before gaits.");
    status(); return true;
  }
  error("Use CAL BEGIN, STATUS, MOVE/STEP leg joint angle, SAVE, HOME, or DEFAULT."); return true;
}
}
