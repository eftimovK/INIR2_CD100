#ifndef INIR2_CD100_COMMANDS_H
#define INIR2_CD100_COMMANDS_H

/*  Notes:

    Most commands receive only [AK] back from the sensor
    (TODO: check this statement, especially for cmd Q)
    except for [I] (i.e. reading settings), 
    where first all the variables are sent formatted
    between [ ], after which [AK] follows.

    Most commands send only the cmd letter,
    except for:
    [J] --> [J0x000000060x000000000x000F4240...0x00030FA6]
    [T] --> [T(Serial No.)]
*/

#define CMD_NORMAL_MODE    'A'
#define CMD_ENGINEERING_MODE    'B'
#define CMD_ENTER_CONFIG   'C'
#define CMD_ON_DEMAND_MODE 'H' // available from 2v18 firmware
// calibration cmds not yet implemented
#define CMD_READ_SETTINGS  'I'
#define CMD_LOAD_SETTINGS  'J'
//#define CMD_RESET_FACTORY  'K'
#define CMD_HUMIDITY_COMP_ON   'L'
#define CMD_HUMIDITY_COMP_OFF  'M'
#define CMD_REQUEST_DATA   'Q' // available from 2v18 firmware
                                // TODO: try it and see answer
#define CMD_RESET_SOFTWARE 'R'
//#define CMD_MULTI_SENSOR_MODE 'S' // not yet implemented
#define CMD_SINGLE_SENSOR_MODE 'T'

#define AK 0x5B414B5D
#define NA 0x5B4E415D

#define START_CHAR 0x0000005B
#define END_CHAR   0x0000005D

#endif