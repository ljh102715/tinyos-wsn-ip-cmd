#include "my_packet.h"

configuration SensorNodeAppC {}
implementation {
  components MainC, SensorNodeC as App, LedsC;

  components ActiveMessageC;
  components new AMReceiverC(AM_MY_PACKET) as RadioReceiver;
  components new AMSenderC(AM_MY_PACKET) as RadioSender;

  components new SensirionSht11C() as Sht11C;
  components new VoltageC() as VoltageSensor;
  components new TimerMilliC() as HelloTimer;
  components new TimerMilliC() as GetEventsRespTimer;

  components TimeSyncC;
  components UserButtonC;

  App.Boot -> MainC.Boot;
  App.Leds -> LedsC;

  App.AMControl -> ActiveMessageC;
  App.AMPacket  -> ActiveMessageC;

  App.RadioReceive -> RadioReceiver.Receive;
  App.AMSend       -> RadioSender.AMSend;
  App.Packet       -> RadioSender.Packet;

  App.Temperature -> Sht11C.Temperature;
  App.Battery     -> VoltageSensor.Read;

  App.GlobalTime   -> TimeSyncC.GlobalTime;
  App.TimeSyncInfo -> TimeSyncC.TimeSyncInfo;

  App.Button -> UserButtonC.Notify;

  App.HelloTimer -> HelloTimer;
  App.GetEventsRespTimer -> GetEventsRespTimer;

  MainC.SoftwareInit -> TimeSyncC;
  TimeSyncC.Boot     -> MainC.Boot;
}