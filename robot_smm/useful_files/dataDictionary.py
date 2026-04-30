#!/usr/bin/env python3
"""
Test SRA parameter read via CoE
"""
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

"""
List of the SMM parameter to read from the SMM. WI-523

"""
smm_parameter_list = [
  # {'no':0x0000,  'bytesize':0,   'datatype':'None',               'access':'no', 'name':"None-existing",               'description':"Parameter 0 is not defined."},
  {'no':0x0001,  'bytesize':2,   'datatype':'uint16_t',             'access':'r',  'name':"MCU Software version",        'description':"MCU Software version of the safety option board SMM."},
  {'no':0x0002,  'bytesize':1,   'datatype':'uint8_t',              'access':'r',  'name':"Hardware Version",            'description':"Hardware version of the SMM."},
  {'no':0x0003,  'bytesize':20,  'datatype':'char[20]',             'access':'r',  'name':"Serial number",               'description':"Serial number of the SMM."},
  {'no':0x0004,  'bytesize':6,   'datatype':'uint16_t + uint32_t',  'access':'r',  'name':"Error code",                  'description':"Error code of the SMM."},
  {'no':0x0005,  'bytesize':6,   'datatype':'uint8_t[6]',           'access':'r',  'name':"System checksum",             'description':"The checksum of the complete parameter file."},
  {'no':0x0006,  'bytesize':4,   'datatype':'uint32_t',             'access':'r',  'name':"Safe Position",               'description':"The safe position from the SMM."},
  {'no':0x0007,  'bytesize':4,   'datatype':'int32_t',              'access':'r',  'name':"Safe Speed",                  'description':"The safe speed from the SMM."},
  {'no':0x0008,  'bytesize':5,   'datatype':'struct',               'access':'r',  'name':"Limit violation information", 'description':"The information which safety function has a limit violation at first."},
  {'no':0x0009,  'bytesize':1,   'datatype':'uint8_t',              'access':'rw', 'name':"Startup done",                'description':"The drive will set this parameter to 0x00, when the start-up of the drive is done."},
  {'no':0x000A,  'bytesize':4,   'datatype':'uint32_t',             'access':'r',  'name':"Temperature",                 'description':"The temperature of the SMM as average between both MCU temperatures. [m°C]"},
  {'no':0x000B,  'bytesize':2,   'datatype':'uint16_t',             'access':'r',  'name':"Parameter Check",             'description':"The result of the safety parameters check as safety parameter number."},
  {'no':0x000C,  'bytesize':2,   'datatype':'uint16_t',             'access':'r',  'name':"Analog Input",                'description':"The analog input value from the SMM."},
  {'no':0x000D,  'bytesize':2,   'datatype':'uint16_t',             'access':'r',  'name':"Status_World_1",              'description':"Copy of the Status_World_1 from FSoE frame."},
  {'no':0x000E,  'bytesize':2,   'datatype':'uint16_t',             'access':'r',  'name':"FSoE Connection ID",          'description':"The Connection ID for the FSoE Connection."},
  {'no':0x000F,  'bytesize':2,   'datatype':'uint16_t',             'access':'r',  'name':"FSoE Watchdog Time",          'description':"The Watchdog timeout for the FSoE Connection."},
  {'no':0x0010,  'bytesize':4,   'datatype':'uint32_t',             'access':'r',  'name':"FSoE SRA CRC",                'description':"The checksum of the safety parameter set."},
  {'no':0x0011,  'bytesize':4,   'datatype':'uint32_t',             'access':'r',  'name':"Position discrepancy",        'description':"The measured discrepancy between primary and secondary position."},
]

def print_smm_information():

  print()
  print("SMM Information")
  print()

  print("+==+============================+===========+====+====+======================================================================+")
  print('|{:^2s}|{:<28s}|{:<10s} |{:^4s}|{:^4s}|{:<70s}|'.format("#", "Parameter Name", "DataType", "size", "Ac", "Description"))
  print("+==+============================+===========+====+====+======================================================================+")
  for param in smm_parameter_list:
    print('|{:^2s}|{:<28s}|{:<10s} |{:^4s}|{:^4s}|{:<70s}|'.format(str(param['no']),
                                                                      param['name'],
                                                                      param['datatype'],
                                                                      str(param['bytesize']),
                                                                      param['access'],
                                                                      param['description']))
  print("+==+============================+===========+====+====+======================================================================+")
