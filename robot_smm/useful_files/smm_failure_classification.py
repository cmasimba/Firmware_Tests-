#!/usr/bin/env python3
"""
WI-336 - Failure classification and behavior
"""
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2022, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

from decimal import DefaultContext
from prettytable import *

smm_failure_list = PrettyTable(['ID', 'Failure', 'Behavior', 'ServiceCom','Safe Field Bus','Safety Function To Perform','Comment'])
smm_failure_list.align['Comment']  = "l"
smm_failure_list.align['Behavior'] = "l"
smm_failure_list.align['Failure']  = "l"
smm_failure_list.max_width = 50
smm_failure_list.set_style(DEFAULT)

smm_failure_list.add_rows(
    [ # ID         Failure                            Behavior                         ServiceCom   SafeFieldBus   SafetyFunctionToPerform    Comment
        [1,  'Input 1 discrepancy',                'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [2,  'Input 2 discrepancy',                'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [3,  'Input 3 discrepancy',                'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [4,  'Input 4 discrepancy',                'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [5,  'Input 1 pulses missing',             'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [6,  'Input 2 pulses missing',             'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [7,  'Input 3 pulses missing',             'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [8,  'Input 4 pulses missing',             'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [9,  'Output 1 discrepancy',               'Internal Failure',                  'Active',   'Active',              'STO',              'Internal discrepancy'],
        [10, 'Output 2 discrepancy',               'Internal Failure',                  'Active',   'Active',              'STO',              'Internal discrepancy'],
        [11, 'Output 1 stuck at',                  'Internal Failure',                  'Active',   'Active',              'SS1',              ''],
        [12, 'Output 2 stuck at',                  'Internal Failure',                  'Active',   'Active',              'SS1',              ''],
        [13, 'STO output discrepancy',             'Internal Failure',                  'Active',   'Active',              'STO',              'Internal discrepancy'],
        [14, 'STO output fault',                   'Internal Failure',                  'Active',   'Active',              'STO',              ''],
        [15, 'Brake output discrepancy',           'Internal Failure',                  'Active',   'Active',              'STO',              'Internal discrepancy'],
        [16, 'Brake output fault',                 'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [17, 'Safety function discrepancy',        'Internal Failure',                  'Active',   'Active',              'STO',              'Internal discrepancy'],
        [18, 'Analog input range fault',           'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [19, 'Analog input common fault',          'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [20, 'Analog input stuck at fault',        'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [21, 'Analog input sampler fault',         'I/O Failure',                       'Active',   'Active',              'SS1',              ''],
        [22, 'Encoder communication fault',        'Internal Failure',                  'Active',   'Active',              'STO',              'The communication with the encoder reported a fatal problem. No valid data is assumed to be available in the worst case.'],
        [23, 'Encoder fault',                      'I/O Failure',                       'Active',   'Active',              'STO',              'The encoder reported an error No valid data is assumed to be available in the worst case.'],
        [24, 'Power supply fault (Vcc)',           'Internal Failure, reset may occur', 'Inactive', 'Inactive',            'STO',              'Undervoltage situations lead to a reset of the SMM.'],
        [25, 'Black-channel config fault',         'Internal Failure',                  'Active',   'Inactive',            'STO',              ''],
        [26, 'Black-channel fault',                'I/O Failure',                       'Active',   'Active',              'SS1',              'The safe fieldbus stack detected a failure (e.g. CRC mismatch, Watchdog).'],
        [27, 'RAM fault',                          'Internal Failure, reset may occur', 'Inactive', 'Inactive',            'STO',              'This state is entered on a best effort basis.'],
        [28, 'Application CRC fault',              'Internal Failure, reset may occur', 'Inactive', 'Inactive',            'STO',              'This state is entered on a best effort basis.'],
        [29, 'CPU fault',                          'Internal Failure, reset may occur', 'Inactive', 'Inactive',            'STO',              'This state is entered on a best effort basis.'],
        [30, 'Stack fault',                        'Internal Failure, reset may occur', 'Inactive', 'Inactive',            'STO',              'This state is entered on a best effort basis.'],
        [31, 'Safety parameters invalid',          'Configuration required',            'Active',   'Active',              'STO',              'The drive will enter the safe state, engaging the brake and removing power at the same time. This happens because the configured sequence is not known'],
        [32, 'Validation failed',                  'Configuration required',            'Active',   'Active',              'STO',              'The drive will stay in the safe state.'],
        [33, 'Authentication failed',              'Configuration required',            'Active',   'Active',              'STO',              'password wrong.'],
        [34, 'Manufacturing parameters invalid',   'Internal Failure',                  'Active',   'Inactive',            'STO',              ''],
        [35, 'Temperature fault',                  'Internal Failure',                  'Active',   'Active',              'STO',              'The temperature will cool down when the drive is switched off.'],
        [36, 'Timing fault',                       'Internal Failure',                  'Inactive', 'Inactive',            'STO',              'Cycle timing violation. The state is entered on a best effort basis.'],
        [37, 'Internal discrepancy',               'Internal Failure',                  'Active',   'Active',              'STO',              'A discrepancy between the two microcontrollers on the SMM was detected'],
        [38, 'Internal fault',                     'Internal Failure',                  'Active',   'Active',              'STO',              'Some unforeseen grave error occurred.'],
        [39, 'IO Fault',                           'I/O Failure',                       'Active',   'Active',              'SS1',              'Some unforeseen error occurred, which can be fixed easily']
    ]
)

print(smm_failure_list)

