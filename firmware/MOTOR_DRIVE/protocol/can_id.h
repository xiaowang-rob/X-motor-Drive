/* 此文件由 protocol/gen_protocol.py 自动生成，请勿手动修改 */
#ifndef PROTO_CAN_ID_H
#define PROTO_CAN_ID_H

#include "cmd_list.h"

enum { CAN_NODE_MASK = 15, CAN_REPLY_BIT = 16, CAN_CODE_SHIFT = 5 };

static inline unsigned can_command(unsigned input)
{
    switch (input) {
    case 8: return CMD_CORE_NRST;
    case 12: return CMD_SYSTEM_RESET;
    case 10: return CMD_PARAM_READ;
    case 11: return CMD_DATA_ASK;
    case 13: return CMD_CAN_STATUS;
    case 2: return CMD_CTRL_CONFIG;
    case 7: return CMD_OPENLOOP_CTRL;
    case 4: return CMD_CUR_TAU_CTRL;
    case 5: return CMD_PID_VEL_CTRL;
    case 6: return CMD_PID_POS_CTRL;
    case 3: return CMD_MIT_CTRL;
    case 1: return CMD_DISABLE;
    case 9: return CMD_SET_ZERO_POS;
    default: return 0;
    }
}

static inline unsigned can_code(unsigned input)
{
    switch (input) {
    case CMD_CORE_NRST: return 8;
    case CMD_SYSTEM_RESET: return 12;
    case CMD_PARAM_READ: return 10;
    case CMD_DATA_ASK: return 11;
    case CMD_CAN_STATUS: return 13;
    case CMD_CTRL_CONFIG: return 2;
    case CMD_OPENLOOP_CTRL: return 7;
    case CMD_CUR_TAU_CTRL: return 4;
    case CMD_PID_VEL_CTRL: return 5;
    case CMD_PID_POS_CTRL: return 6;
    case CMD_MIT_CTRL: return 3;
    case CMD_DISABLE: return 1;
    case CMD_SET_ZERO_POS: return 9;
    default: return 0;
    }
}

#endif
