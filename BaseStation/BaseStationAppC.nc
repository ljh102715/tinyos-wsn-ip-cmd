#include "my_packet.h"

configuration BaseStationAppC {}
implementation {
  components MainC, BaseStationC as App, LedsC;

  components ActiveMessageC;
  components new AMReceiverC(AM_MY_PACKET) as RadioReceiver;
  components new AMSenderC(AM_MY_PACKET) as RadioSender;

  components SerialActiveMessageC;
  components new SerialAMReceiverC(AM_MY_PACKET) as SerialReceiver;
  components new SerialAMSenderC(AM_MY_PACKET) as SerialSender;

  components TimeSyncC;

  App.Boot -> MainC.Boot;
  App.Leds -> LedsC;

  App.RadioControl  -> ActiveMessageC;
  App.RadioReceive  -> RadioReceiver.Receive;
  App.RadioSend     -> RadioSender.AMSend;
  App.RadioPacket   -> RadioSender.Packet;
  App.RadioAMPacket -> RadioReceiver.AMPacket;

  App.SerialControl  -> SerialActiveMessageC;
  App.SerialReceive  -> SerialReceiver.Receive;
  App.SerialSend     -> SerialSender.AMSend;
  App.SerialPacket   -> SerialSender.Packet;
  App.SerialAMPacket -> SerialSender.AMPacket;

  MainC.SoftwareInit -> TimeSyncC;
  TimeSyncC.Boot     -> MainC.Boot;
}