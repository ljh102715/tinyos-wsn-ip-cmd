#undef TOS_NODE_ID
#define TOS_NODE_ID 3

#include "Timer.h"
#include "my_packet.h"

module SensorNodeC {
  uses interface Boot;
  uses interface Leds;
  uses interface Timer<TMilli> as Timer0;

  uses interface SplitControl as AMControl;
  uses interface AMSend;
  uses interface Packet;

  uses interface Read<uint16_t> as Temperature;
  uses interface Read<uint16_t> as Battery;
  uses interface LocalTime<TMilli> as LocalTime;
  uses interface GlobalTime<TMilli> as GlobalTime;
  uses interface TimeSyncInfo;
}
implementation {

  message_t txMsg;
  my_packet_t sample;

  bool radioReady = FALSE;
  bool sending = FALSE;
  bool sensing = FALSE;

  uint16_t seq_num = 0;

  void captureSampleTime() {
    uint32_t localTs;
    uint32_t globalTs;

    localTs = call LocalTime.get();
    globalTs = localTs;

    sample.local_timestamp  = localTs;
    sample.global_timestamp = 0xFFFFFFFFUL;
    sample.ftsp_valid       = 0;
    sample.ftsp_root_id     = call TimeSyncInfo.getRootID();

    if (call GlobalTime.local2Global(&globalTs) == SUCCESS) {
      sample.global_timestamp = globalTs;
      sample.ftsp_valid = 1;
    }
  }

  void sendPacket() {
    my_packet_t* payload;

    if (!radioReady || sending) {
      sensing = FALSE;
      return;
    }

    payload = (my_packet_t*)call Packet.getPayload(&txMsg, sizeof(my_packet_t));
    if (payload == NULL) {
      sensing = FALSE;
      return;
    }

    *payload = sample;

    if (call AMSend.send(BASE_STATION_ADDR, &txMsg, sizeof(my_packet_t)) == SUCCESS) {
      sending = TRUE;
      seq_num++;
    }

    sensing = FALSE;
  }

  event void Boot.booted() {
    seq_num = 0;
    call AMControl.start();
  }

  event void AMControl.startDone(error_t err) {
    if (err == SUCCESS) {
      radioReady = TRUE;
      call Timer0.startPeriodic(SAMPLE_PERIOD_MS);
    }
    else {
      call AMControl.start();
    }
  }

  event void AMControl.stopDone(error_t err) {
  }

  event void Timer0.fired() {
    if (!radioReady || sending || sensing) {
      return;
    }

    sensing = TRUE;

    sample.node_id = TOS_NODE_ID;
    sample.seq_num = seq_num;

    /*
     * Capture sensing timestamp just before starting sensor reads.
     * local_timestamp  : local clock since node boot
     * global_timestamp : FTSP global time if synchronized
     */
    captureSampleTime();

    sample.temperature   = 0xFFFF;
    sample.battery_level = 0xFFFF;

    call Leds.led0Toggle();

    if (call Temperature.read() != SUCCESS) {
      sensing = FALSE;
    }
  }

  event void Temperature.readDone(error_t result, uint16_t val) {
    if (!sensing) {
      return;
    }

    if (result == SUCCESS) {
      sample.temperature = val;
    }

    if (call Battery.read() != SUCCESS) {
      sendPacket();
    }
  }

  event void Battery.readDone(error_t result, uint16_t val) {
    if (!sensing) {
      return;
    }

    if (result == SUCCESS) {
      sample.battery_level = val;
    }

    sendPacket();
  }

  event void AMSend.sendDone(message_t* msg, error_t error) {
    if (msg == &txMsg) {
      sending = FALSE;

      if (error == SUCCESS) {
        call Leds.led1Toggle();
      }
      else {
        call Leds.led2Toggle();
      }
    }
  }
}