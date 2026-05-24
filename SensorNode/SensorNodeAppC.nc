#include "my_packet.h"

configuration SensorNodeAppC {}
implementation {
  components MainC, SensorNodeC as App, LedsC;
  components new TimerMilliC() as Timer0;

  components ActiveMessageC;
  components new AMSenderC(AM_MY_PACKET) as RadioSender;

  components new SensirionSht11C() as Sht11C;
  components new VoltageC() as VoltageSensor;
  components LocalTimeMilliC;

  components TimeSyncC;

  App.Boot   -> MainC.Boot;
  App.Leds   -> LedsC;
  App.Timer0 -> Timer0;

  App.AMControl -> ActiveMessageC;
  App.AMSend    -> RadioSender;
  App.Packet    -> RadioSender;

  App.Temperature -> Sht11C.Temperature;
  App.Battery     -> VoltageSensor.Read;
  App.LocalTime   -> LocalTimeMilliC;

  App.GlobalTime   -> TimeSyncC.GlobalTime;
  App.TimeSyncInfo -> TimeSyncC.TimeSyncInfo;

  MainC.SoftwareInit -> TimeSyncC;
  TimeSyncC.Boot     -> MainC.Boot;
}