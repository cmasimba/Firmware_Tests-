#!/usr/bin/python3

import sys
import struct
import numpy as np
from crcCalculator import calcCRC32

if __name__ == '__main__':
    #load the hexfile
    binary_file_name = "default_file_name"
    endianness="<"

    #*********************************************
    #ParameterDownloadFile_t
    #*********************************************
    # Parameter Struct Version
    usedParameterStructVersion = np.uint16(65) # Don't change this

    #/*********************************************
    # * Group: General
    # *********************************************/
    #/*! Name of the drive, given by the engineer */
    driveName = bytes("Default Value", "UTF8")

    #/*! Specifies if the safe fieldbus is enabled. */
    safeFieldbusActivation = np.uint8(0)

    #/*! Specifies the the safe address. */
    safeAddress = np.uint16(1)

    # Parameter download via FSoE
    fsoeDownload = np.uint8(0)

    #/*********************************************
    # * Group: Digital I/O
    # *********************************************/
    #/*! Defines if an acknowledge via the non-safe drive interface is allowed. */
    allowAcknowledgeViaDrive = np.uint8(0xFF)

    #/*! Defines which input is used as acknowledge input. */
    acknowledgeConfiguredInput = np.uint8(0)

    #/*! Defines if test pulses are expected on the related dual input. */
    dualInputTestPulseDetection = np.uint8(0)

    #/*! Defines the debounce filter time. */
    dualInputFilterTime = np.uint8(4)

    #/*! Defines the maximum expected distance between test pulses on the dual
    # * inputs. In other words, when is the latest point the next test pulse has
    # * to be detected. */
    dualInputTestPulseDistance = np.uint16(1000)

    #/*! Define if test pulses on the safe digital outputs are performed. */
    dualOutputTestPulseActivation = np.uint8(0)

    #/*! Defines the safety function to be output via the dual output. */
    dualOutputConfiguration = np.uint8([0,0])

    #/*********************************************
    # * Group: Analog input
    # *********************************************/

    #/*! Analog input gain */
    analogInput1Gain = np.int32(0)

    #/*! 16-bit value of analog input offset  */
    analogInput1Offset = np.int16(0)

    #/*! Analog input gain */
    analogInput2Gain = np.int32(0)

    #/*! 16-bit value of analog input offset */
    analogInput2Offset = np.int16(0)

    #/*! TBD add description */
    analogAllowedError = np.uint32(0)

    #/*********************************************
    # * Group: Encoder1
    # *********************************************/

    #/*! The encoder which is used as the primary encoder. */
    encoderInterface = np.uint8(0)

    #/*! The encoder resolution in increments per revolution. */
    encoderResolution = np.uint32(0x100000)

    #/*! Number of multiturn bits. */
    encoderMultiTurnBits = np.uint8(0)

    #/*! Clock frequency of the encoder (Needed for BiSS sniffing / reading) */
    encoderClockFrequency = np.uint8(12)

    #/*! Defines the timeout for the encoder
    # * (Needed for BiSS sniffing / reading) */
    encoderTimeout = np.uint16(36)

    # Multiturn Counting by SMM
    encoderMultiturnCounting = np.uint8(0)

    #/*! Which information is provided via the second encoder interface */
    encoderVerification = np.uint8(0)

    #/*! The resolution of the encoder used for verification.
    # * This number is not always a multiple of two! */
    encoderVerificationResolution = np.uint32(0x100000)

    #/*! The number of multiturn bits of the encoder used for verification. */
    encoderVerificationMultiturn = np.uint8(0)

    #/*********************************************
    # * Group: Encoder2 (Speed/Position)
    # *********************************************/

    #/*! Speed is computed over this time interval. The software will store the
    # * position data over this time interval and compute the difference between
    # * the selected entries.
    # * The speed is then divided by the time selected. The time is given
    # * in 0.001s. */
    speedComputationTime = np.uint8(4)

    #/*! The dual input which triggers the encoder position reset */
    encoderResetInput = np.uint8(0)

    #/*! Position that the drive returns directly after the encoder position
    # * reset has been invoked. */
    absolutePositionOnReset = np.uint32(0)

    #/* TBD ich erwarte hier noch Änderungen. Wenn fix, Beschreibung ergänzen! */
    encoderTestPositionDiscrepancy = np.uint16(100)
    encoderTestSpeedDiscrepancy = np.uint16(100)
    encoderTestTime = np.uint16(200)
    encoderVerificationNumerator = np.int16(1)
    encoderVerificationDenominator = np.uint16(1)

    #/*********************************************
    # * Group: STO / SBC
    # *********************************************/
    #/*! Specifies the associated safe digital input used for activation of the
    # * safety function. */
    STOConfiguredInput = np.uint8(0)

    #/*! Specifies the restart behavior for STO. */
    STORestartBehavior = np.uint8(0)

    #/*! Defines the time delay between brake engagement (t0) and STO
    # * activation (t1).
    # * This time delay allows the brake to close and be effective before
    # * activating STO. */
    t_PT_SBC = np.uint16(200)

    #/*! Defines if a STO request requests the brake */
    brakeWithSTO = np.uint8(0xFF)

    #/*********************************************
    # * Group: SOS
    # *********************************************/
    #/*! Specifies the associated safe digital input used for activation of
    # * the safety function. */
    SOSConfiguredInput = np.uint8(0)

    #/*! Initial delay (drive is given to slow down) before SOS supervision. */
    t_D_SOS = np.uint16(200)

    #/*! The limit within the speed is accepted as zero. */
    n_Zero_SOS = np.uint32(20)

    #/*! The limit within the position is accepted. */
    s_Zero_SOS = np.uint32(100)

    #/*! SOS restart acknowledge behavior */
    SOSRestartBehavior = np.uint8(0)

    #/*********************************************
    # * Group: SS1
    # *********************************************/
    #/*! Specifies the associated safe digital input used for activation of
    # * the safety function. */
    SS1ConfiguredInput = np.uint8(0)

    #/*! The maximum time of the stop procedure. */
    t_SS1 = np.uint16(1000)

    #/*! Indicate whether the deceleration monitoring is enabled or not.
    # * In other words: if enabled SS1-r is performed, else SS1-t */
    decelerationMonitoring = np.uint8(0)

    #/*! Initial delay (drive is given to decelerate) before SS1 supervision. */
    t_D_SS1 = np.uint16(20)

    #/*! The time, the speed has to be within the limits before we activate
    # * the final state (early activation). */
    t_L_SS1 = np.uint16(20)

    #/*!  The limit for the deceleration. */
    a_SS1 = np.int32(0)

    #/*!  The limit within the speed is accepted as zero. */
    n_Zero_SS1 = np.int32(10)

    #/*********************************************
    # * Group: SS2
    # *********************************************/
    #/*! Specifies the associated safe digital input used for activation
    # * of the safety function. */
    SS2ConfiguredInput = np.uint8(0)

    #/*! The maximum time of the stop procedure. */
    t_SS2 = np.uint16(1000)

    #/*! Initial delay (drive is given to decelerate) before SS2 supervision. */
    t_D_SS2 = np.uint16(20)

    #/*! The time, the speed has to be within the limits before we activate
    # * the final state (early activation). */
    t_L_SS2 = np.uint16(20)

    #/*!  The limit for the deceleration. */
    a_SS2 = np.int32(0)

    #/*! The configured fault reaction. */
    SS2LimitViolationReaction = np.uint32(0x66400001)

    #/*********************************************
    # * Group: SLS1, SLS2, SLS3, SLS4
    # *********************************************/

    #/*! Specifies the associated dual input used for activation of
    # * the safety function. */
    SLSConfiguredInput = np.uint8([0,0,0,0])

    #/*! The maximum time for the deceleration. */
    t_SLS = np.uint16([200,200,200,200])

    #/*! Initial delay before SLS supervision. */
    t_D_SLS = np.uint16([20,20,20,20])

    #/*! The time the speed has to be within the limits before we activate
    # * the final state(early activation). */
    t_L_SLS = np.uint16([20,20,20,20])

    #/*! The limit for the deceleration. */
    a_SLS = np.int32([0,0,0,0])

    #/*! The limit within the speed is accepted. */
    n_SLS = np.int32([100000,100000,100000,100000])

    #/*! Configurable fault reaction for SLS. */
    SLSLimitViolationReaction = np.uint32([0x66400001,0x66400001,0x66400001,0x66400001])

    #/*********************************************
    # * Group: SMS
    # *********************************************/
    #/*! SMS speed maximum positive value (n_pos_max_SMS) */
    n_pos_max = np.int32(0)

    #/*! SMS speed maximum negative value (n_pos_min_SMS) */
    n_neg_max = np.int32(0)

    #/*! Limit violation reaction of the safety function */
    SMSLimitViolationReaction = np.uint32(0x66400001)




    packFormat = endianness+"H24sBHBBBBBHB2BihihIBIBBHBBIBBBIHHHhHBBHBBHiIBBHBHHiiBHHHiI4B4H4H4H4i4i4IiiI"

    #define struct
    parameters=struct.pack(packFormat,
            usedParameterStructVersion,
            driveName,
            safeFieldbusActivation,
            safeAddress,
            fsoeDownload,
            allowAcknowledgeViaDrive,
            acknowledgeConfiguredInput,
            dualInputTestPulseDetection,
            dualInputFilterTime,
            dualInputTestPulseDistance,
            dualOutputTestPulseActivation,
            dualOutputConfiguration[0],
            dualOutputConfiguration[1],
            analogInput1Gain,
            analogInput1Offset,
            analogInput2Gain,
            analogInput2Offset,
            analogAllowedError,
            encoderInterface,
            encoderResolution,
            encoderMultiTurnBits,
            encoderClockFrequency,
            encoderTimeout,
            encoderMultiturnCounting,
            encoderVerification,
            encoderVerificationResolution,
            encoderVerificationMultiturn,
            speedComputationTime,
            encoderResetInput,
            absolutePositionOnReset,
            encoderTestPositionDiscrepancy,
            encoderTestSpeedDiscrepancy,
            encoderTestTime,
            encoderVerificationNumerator,
            encoderVerificationDenominator,
            STOConfiguredInput,
            STORestartBehavior,
            t_PT_SBC,
            brakeWithSTO,
            SOSConfiguredInput,
            t_D_SOS,
            n_Zero_SOS,
            s_Zero_SOS,
            SOSRestartBehavior,
            SS1ConfiguredInput,
            t_SS1,
            decelerationMonitoring,
            t_D_SS1,
            t_L_SS1,
            a_SS1,
            n_Zero_SS1,
            SS2ConfiguredInput,
            t_SS2,
            t_D_SS2,
            t_L_SS2,
            a_SS2,
            SS2LimitViolationReaction,
            SLSConfiguredInput[0],
            SLSConfiguredInput[1],
            SLSConfiguredInput[2],
            SLSConfiguredInput[3],
            t_SLS[0],
            t_SLS[1],
            t_SLS[2],
            t_SLS[3],
            t_D_SLS[0],
            t_D_SLS[1],
            t_D_SLS[2],
            t_D_SLS[3],
            t_L_SLS[0],
            t_L_SLS[1],
            t_L_SLS[2],
            t_L_SLS[3],
            a_SLS[0],
            a_SLS[1],
            a_SLS[2],
            a_SLS[3],
            n_SLS[0],
            n_SLS[1],
            n_SLS[2],
            n_SLS[3],
            SLSLimitViolationReaction[0],
            SLSLimitViolationReaction[1],
            SLSLimitViolationReaction[2],
            SLSLimitViolationReaction[3],
            n_pos_max,
            n_neg_max,
            SMSLimitViolationReaction
           )
    #calculate header CRC
    crc=calcCRC32(parameters, len(parameters), 0xFFFFFFFF)

    sys.stdout.write('\n\nParameter binary file is being created ...\n')
    sys.stdout.write('\nCalculated CRC: \033[92m0x{:8X}\033[0m'.format(crc))

    crc_binary = struct.pack(endianness+"I",crc)
    binary = parameters + crc_binary

    sys.stdout.write('\nBinary file size: {:>4d} [bytes]\n'.format(len(binary)))

    sys.stdout.write('\nPlease enter file name to save: ')
    binary_file_name = input()
    binary_file_name += ".bin"

    with open(binary_file_name, "wb") as outFile:
            outFile.write(binary)

    sys.stdout.write('\nFile \033[1m{:s}\033[0m saved successfully.\n\n'.format(binary_file_name))

