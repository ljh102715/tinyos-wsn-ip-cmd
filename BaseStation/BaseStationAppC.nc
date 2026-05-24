#include "my_packet.h"

configuration BaseStationAppC {}
implementation {
  components MainC, BaseStationC as App, LedsC;

  components ActiveMessageC;
  components new AMReceiverC(AM_MY_PACKET) as RadioReceiver;

  components SerialActiveMessageC;
  components new SerialAMSenderC(AM_MY_PACKET) as SerialSender;

  components TimeSyncC;

  App.Boot -> MainC.Boot;
  App.Leds -> LedsC;

  App.RadioControl  -> ActiveMessageC;
  App.RadioReceive  -> RadioReceiver.Receive;
  App.RadioAMPacket -> RadioReceiver.AMPacket;

  App.SerialControl  -> SerialActiveMessageC;
  App.SerialSend     -> SerialSender.AMSend;
  App.SerialPacket   -> SerialSender.Packet;
  App.SerialAMPacket -> SerialSender.AMPacket;

  MainC.SoftwareInit -> TimeSyncC;
  TimeSyncC.Boot     -> MainC.Boot;
}
