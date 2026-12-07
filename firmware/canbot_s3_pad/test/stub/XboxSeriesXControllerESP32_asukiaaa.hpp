#pragma once
// host stub: same names as the real library, the test sets the pad state directly
struct XboxControllerNotificationParser { static const uint16_t maxJoy = 0xffff;
  bool btnA=0,btnB=0,btnX=0,btnY=0,btnSelect=0,btnStart=0,btnLB=0,btnRB=0,btnDirUp=0,btnDirDown=0; uint16_t joyLVert=0x7fff; };
struct NimBLEDevice { static bool deleteAllBonds(){return true;} };
namespace XboxSeriesXControllerESP32_asukiaaa { struct Core { XboxControllerNotificationParser xboxNotif; uint8_t battery=80;
  void begin(){} void onLoop(){} bool isConnected(){return true;} bool isWaitingForFirstNotification(){return false;}
  String buildDeviceAddressStr(){return String("sim");} }; }
