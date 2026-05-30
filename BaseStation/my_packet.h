#ifndef MY_PACKET_H
#define MY_PACKET_H

enum {
  AM_MY_PACKET       = 0x93,
  BASE_STATION_ADDR  = 5,

  MSG_CMD_REQ        = 1,
  MSG_CMD_RESP       = 2,

  CMD_GET_LED        = 1,
  CMD_SET_LED        = 2,
  CMD_GET_VOLTAGE    = 3,
  CMD_GET_TEMP       = 4,
  CMD_GET_CHANNEL    = 5,
  CMD_GET_TX_POWER   = 6,

  CMD_GET_LOCALTIME  = 7,
  CMD_GET_GLOBALTIME = 8,
  CMD_GET_FTSP_VALID = 9,
  CMD_GET_FTSP_ROOT  = 10,

  CMD_GET_EVENTS     = 11,
  CMD_CLEAR_EVENTS   = 12,

  CMD_NODE_HELLO      = 13,
  CMD_GET_NEXT_ALIVE  = 14,
  CMD_EVENT_FORWARD   = 15,

  STATUS_OK          = 0,
  STATUS_ERROR       = 1,
  STATUS_BUSY        = 2,
  STATUS_UNKNOWN_CMD = 3,
  STATUS_DONE        = 4,
  STATUS_EMPTY       = 5,
};

typedef nx_struct my_packet {
  nx_uint8_t  msg_type;
  nx_uint8_t  cmd;
  nx_uint16_t seq_num;
  nx_uint16_t src;
  nx_uint16_t target;
  nx_uint16_t value;
  nx_uint8_t  status;

  nx_uint32_t time_value;

  nx_uint8_t  event_index;
  nx_uint8_t  event_count;
  nx_uint16_t event_owner;
  nx_uint16_t event_id;
  nx_uint16_t event_value;
} my_packet_t;

#endif