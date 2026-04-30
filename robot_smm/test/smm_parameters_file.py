
__author__ = "Synapticon GmbH"
__copyright__ = "Copyright 2025, Synapticon GmbH"
__license__ = "Closed"
__email__ = "support@synapticon.com"

from typing import Any, BinaryIO, Dict, Optional, Union
import cstruct
from useful_files.crcCalculator import calcCRC32

# SMM defines
SAFE_ENCODER_RESOLUTION = 16 # bits
SAFETY_REACTION_TIME_MS = 3 # ms

class State(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum State_type {
            DISABLE = 0x00,
            ENABLE = 0xFF
        };
    """

    def __str__(self):
        return {
            State.DISABLE: "Disable",
            State.ENABLE: "Enable",
        }[self]

class OutputSource(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum OutputSource_Type {
            OUTPUT_SOURCE_OUTPUT_UNUSED = 0,
            OUTPUT_SOURCE_STO = 1,
            OUTPUT_SOURCE_SS1 = 2,
            OUTPUT_SOURCE_SS2 = 3,
            OUTPUT_SOURCE_SOS = 4,
            OUTPUT_SOURCE_SLS_1 = 5,
            OUTPUT_SOURCE_SLS_2 = 6,
            OUTPUT_SOURCE_SLS_3 = 7,
            OUTPUT_SOURCE_SLS_4 = 8,
            OUTPUT_SOURCE_SMS = 9,
            OUTPUT_SOURCE_SBC = 10,
            OUTPUT_SOURCE_FIELDBUS_1 = 11,
            OUTPUT_SOURCE_FIELDBUS_2 = 12,
            OUTPUT_SOURCE_OUTPUT_HIGH = 13
        };
    """

    def __str__(self):
        return {
            OutputSource.OUTPUT_SOURCE_OUTPUT_UNUSED: "Not used",
            OutputSource.OUTPUT_SOURCE_STO: "STO",
            OutputSource.OUTPUT_SOURCE_SS1: "SS1",
            OutputSource.OUTPUT_SOURCE_SS2: "SS2",
            OutputSource.OUTPUT_SOURCE_SOS: "SOS",
            OutputSource.OUTPUT_SOURCE_SLS_1: "SLS1",
            OutputSource.OUTPUT_SOURCE_SLS_2: "SLS2",
            OutputSource.OUTPUT_SOURCE_SLS_3: "SLS3",
            OutputSource.OUTPUT_SOURCE_SLS_4: "SLS4",
            OutputSource.OUTPUT_SOURCE_SMS: "SMS",
            OutputSource.OUTPUT_SOURCE_SBC: "SBC",
            OutputSource.OUTPUT_SOURCE_FIELDBUS_1: "Fieldbus 1",
            OutputSource.OUTPUT_SOURCE_FIELDBUS_2: "Fieldbus 2",
            OutputSource.OUTPUT_SOURCE_OUTPUT_HIGH: "Output High",
        }[self]

class OutputPulseActive(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum OutputPulseActive_Type {
            OUTPUT_PULSE_ACTIVE_NONE = 0x0,
            OUTPUT_PULSE_ACTIVE_OUTPUT1 = 0x1,
            OUTPUT_PULSE_ACTIVE_OUTPUT2 = 0x2,
            OUTPUT_PULSE_ACTIVE_OUTPUT1_2 = 0x3
        };
    """
    def __str__(self):
        return {
            OutputPulseActive.OUTPUT_PULSE_ACTIVE_NONE: "None",
            OutputPulseActive.OUTPUT_PULSE_ACTIVE_OUTPUT1: "Output 1 Active",
            OutputPulseActive.OUTPUT_PULSE_ACTIVE_OUTPUT2: "Output 2 Active",
            OutputPulseActive.OUTPUT_PULSE_ACTIVE_OUTPUT1_2: "Output 1 and 2 Active",
        }[self]

class ResAckBehavior(cstruct.CEnum):
    """
    STO Restart acknowledge behavior:
    0: Automatic restart for STO (When the STO condition is removed, the STO outputs get active immediately)
    1: Acknowledge required to restart after STO (When the STO condition is removed, an acknowledge is required before STO outputs get active)
    """
    __size__ = 1
    __def__ = """
        enum ResAckBehavior_Type {
            AUTOMATIC_RESTART = 0,
            ACKNOWLEDGE_REQUIRED = 1
        };
    """
    def __str__(self):
        return {
            ResAckBehavior.AUTOMATIC_RESTART: "Automatic Restart",
            ResAckBehavior.ACKNOWLEDGE_REQUIRED: "Acknowledge Required",
        }[self]

class LimitViolationReaction(cstruct.CEnum):
    __size__ = 4
    __def__ = """
        enum LimitViolationReact_type {
            STO = 0x66400001,
            SS1 = 0x66500001,
            SS2 = 0x66700001,
            SOS = 0x66680001
        };
    """

    def __str__(self):
        return {
            LimitViolationReaction.STO: "Limit Violation Reaction STO",
            LimitViolationReaction.SS1: "Limit Violation Reaction SS1",
            LimitViolationReaction.SS2: "Limit Violation Reaction SS2",
            LimitViolationReaction.SOS: "Limit Violation Reaction SOS",
        }[self]

class EncoderClock(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum EncoderClock_Type {
            ENCODER_CLOCK_1000KHZ = 0,
            ENCODER_CLOCK_1042KHZ = 1,
            ENCODER_CLOCK_1087KHZ = 2,
            ENCODER_CLOCK_1136KHZ = 3,
            ENCODER_CLOCK_1190KHZ = 4,
            ENCODER_CLOCK_1250KHZ = 5,
            ENCODER_CLOCK_1316KHZ = 6,
            ENCODER_CLOCK_1389KHZ = 7,
            ENCODER_CLOCK_1471KHZ = 8,
            ENCODER_CLOCK_1563KHZ = 9,
            ENCODER_CLOCK_1667KHZ = 10,
            ENCODER_CLOCK_1786KHZ = 11,
            ENCODER_CLOCK_1923KHZ = 12,
            ENCODER_CLOCK_2083KHZ = 13,
            ENCODER_CLOCK_2273KHZ = 14,
            ENCODER_CLOCK_2500KHZ = 15,
            ENCODER_CLOCK_2778KHZ = 16,
            ENCODER_CLOCK_3125KHZ = 17,
            ENCODER_CLOCK_3571KHZ = 18,
            ENCODER_CLOCK_4167KHZ = 19,
            ENCODER_CLOCK_5000KHZ = 20
        };
    """

    def __str__(self):
        return {
            EncoderClock.ENCODER_CLOCK_1000KHZ: "1000 KHz",
            EncoderClock.ENCODER_CLOCK_1042KHZ: "1042 KHz",
            EncoderClock.ENCODER_CLOCK_1087KHZ: "1087 KHz",
            EncoderClock.ENCODER_CLOCK_1136KHZ: "1136 KHz",
            EncoderClock.ENCODER_CLOCK_1190KHZ: "1190 KHz",
            EncoderClock.ENCODER_CLOCK_1250KHZ: "1250 KHz",
            EncoderClock.ENCODER_CLOCK_1316KHZ: "1316 KHz",
            EncoderClock.ENCODER_CLOCK_1389KHZ: "1389 KHz",
            EncoderClock.ENCODER_CLOCK_1471KHZ: "1471 KHz",
            EncoderClock.ENCODER_CLOCK_1563KHZ: "1563 KHz",
            EncoderClock.ENCODER_CLOCK_1667KHZ: "1667 KHz",
            EncoderClock.ENCODER_CLOCK_1786KHZ: "1786 KHz",
            EncoderClock.ENCODER_CLOCK_1923KHZ: "1923 KHz",
            EncoderClock.ENCODER_CLOCK_2083KHZ: "2083 KHz",
            EncoderClock.ENCODER_CLOCK_2273KHZ: "2273 KHz",
            EncoderClock.ENCODER_CLOCK_2500KHZ: "2500 KHz",
            EncoderClock.ENCODER_CLOCK_2778KHZ: "2778 KHz",
            EncoderClock.ENCODER_CLOCK_3125KHZ: "3125 KHz",
            EncoderClock.ENCODER_CLOCK_3571KHZ: "3571 KHz",
            EncoderClock.ENCODER_CLOCK_4167KHZ: "4167 KHz",
            EncoderClock.ENCODER_CLOCK_5000KHZ: "5000 KHz"
        }[self]

class EncoderVerification(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum EncoderVerification_Type {
            ENCODER_VERIFICATION_NONE = 0,
            ENCODER_VERIFICATION_RELATIVE_POSITION = 1,
            ENCODER_VERIFICATION_ESTIMATED_MOTOR_SPEED  = 2
        };
    """

    def __str__(self):
        return {
            EncoderVerification.ENCODER_VERIFICATION_NONE: "None",
            EncoderVerification.ENCODER_VERIFICATION_RELATIVE_POSITION: "Relative Position",
            EncoderVerification.ENCODER_VERIFICATION_ESTIMATED_MOTOR_SPEED: "Estimated Motor Speed"
        }[self]

class InputPulseActive(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum InputPulseActive_Type {
            INPUT_PULSE_ACTIVE_NONE       = 0x0,
            INPUT_PULSE_ACTIVE_INPUT1     = 0x1,
            INPUT_PULSE_ACTIVE_INPUT2     = 0x2,
            INPUT_PULSE_ACTIVE_INPUT1_2   = 0x3,
            INPUT_PULSE_ACTIVE_INPUT3     = 0x4,
            INPUT_PULSE_ACTIVE_INPUT1_3   = 0x5,
            INPUT_PULSE_ACTIVE_INPUT2_3   = 0x6,
            INPUT_PULSE_ACTIVE_INPUT1_2_3 = 0x7,
            INPUT_PULSE_ACTIVE_INPUT4     = 0x8,
            INPUT_PULSE_ACTIVE_INPUT1_4   = 0x9,
            INPUT_PULSE_ACTIVE_INPUT2_4   = 0xA,
            INPUT_PULSE_ACTIVE_INPUT1_2_4 = 0xB,
            INPUT_PULSE_ACTIVE_INPUT3_4   = 0xC,
            INPUT_PULSE_ACTIVE_INPUT1_3_4 = 0xD,
            INPUT_PULSE_ACTIVE_INPUT2_3_4 = 0xE,
            INPUT_PULSE_ACTIVE_INPUT1_2_3_4 = 0xF
        };
    """

    def __str__(self):
        return {
            InputPulseActive.INPUT_PULSE_ACTIVE_NONE: "None",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1: "Input 1",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT2: "Input 2",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_2: "Input 1 and 2",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT3: "Input 3",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_3: "Input 1 and 3",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT2_3: "Input 2 and 3",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_2_3: "Input 1, 2 and 3",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT4: "Input 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_4: "Input 1 and 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT2_4: "Input 2 and 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_2_4: "Input 1, 2 and 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT3_4: "Input 3 and 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_3_4: "Input 1, 3 and 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT2_3_4: "Input 1, 3 and 4",
            InputPulseActive.INPUT_PULSE_ACTIVE_INPUT1_2_3_4: "Input 1, 2, 3 and 4",
        }[self]

class InputSource(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum InputSource_Type {
            INPUT_SOURCE_NONE = 0,
            INPUT_SOURCE_DUAL_INPUT1 = 1,
            INPUT_SOURCE_DUAL_INPUT2 = 2,
            INPUT_SOURCE_DUAL_INPUT3 = 3,
            INPUT_SOURCE_DUAL_INPUT4 = 4
        };
    """

    def __str__(self):
        return {
            InputSource.INPUT_SOURCE_NONE: "None",
            InputSource.INPUT_SOURCE_DUAL_INPUT1: "Input 1",
            InputSource.INPUT_SOURCE_DUAL_INPUT2: "Input 2",
            InputSource.INPUT_SOURCE_DUAL_INPUT3: "Input 3",
            InputSource.INPUT_SOURCE_DUAL_INPUT4: "Input 4",
        }[self]

class EncoderInterface(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum EncoderInterface_Type {
            ENCODERIF_NONE = 0,
            ENCODERIF_IF_1_BiSS = 1,
            ENCODERIF_IF_1_SINCOS = 2,
            ENCODERIF_IF_1_ABI = 3,
            ENCODERIF_IF_1_BiSS_SINCOS = 4,
            ENCODERIF_IF_2_BiSS = 5,
            ENCODERIF_IF_2_SINCOS = 6,
            ENCODERIF_IF_2_ABI = 7,
            ENCODERIF_IF_2_BiSS_SINCOS = 8,
            ENCODERIF_IF_3_BiSS = 9,
            ENCODERIF_ANY_EXTERNAL = 10
        };
    """

    def __str__(self):
        return {
            EncoderInterface.ENCODERIF_NONE: "None",
            EncoderInterface.ENCODERIF_IF_1_BiSS: "Connector 1 - BiSS",
            EncoderInterface.ENCODERIF_IF_1_SINCOS: "Connector 1 - Sin/Cos",
            EncoderInterface.ENCODERIF_IF_1_ABI: "Connector 1 - ABI",
            EncoderInterface.ENCODERIF_IF_1_BiSS_SINCOS: "Connector 1 - BiSS + Sin/Cos",
            EncoderInterface.ENCODERIF_IF_2_BiSS: "Connector 2 - BiSS",
            EncoderInterface.ENCODERIF_IF_2_SINCOS: "Connector 2 - Sin/Cos",
            EncoderInterface.ENCODERIF_IF_2_ABI: "Connector 2 - ABI",
            EncoderInterface.ENCODERIF_IF_2_BiSS_SINCOS: "Connector 2 - BiSS + Sin/Cos",
            EncoderInterface.ENCODERIF_IF_3_BiSS: "Connector 3 - BiSS",
            EncoderInterface.ENCODERIF_ANY_EXTERNAL: "Any external encoder from SOMANET",
        }[self]

class TorqueSource(cstruct.CEnum):
    __size__ = 1
    __def__ = """
        enum TorqueSource_Type {
            TORQUE_SOURCE_CURRENT = 0,
            TORQUE_SOURCE_INPUT = 1
        };
    """

    def __str__(self):
        return {
            TorqueSource.TORQUE_SOURCE_CURRENT: "Current",
            TorqueSource.TORQUE_SOURCE_INPUT: "Input",
        }[self]

class SmmLW1ParametersFilePack(cstruct.MemCStruct):
    __byte_order__ = cstruct.LITTLE_ENDIAN

    # def __init__(self) -> None:
    #     super().__init__()
    #     print(f'Initializing SMM LW 1 Parameters File Pack')

    __def__ = """
        /*******************************************************************************
        *** Global definitions
        ******************************************************************************/
        /*! Safety Parameter Download File (SPDF) : The drive name length */
        #define SPDF_DRIVE_NAME_LENGTH          24

        /*! The number of digital outputs */
        #define SPDF_NUMBER_OF_DUAL_OUTPUTS     2

        /*! The number of digital outputs */
        #define SPDF_NUMBER_OF_SLS_INSTANCES    4

        /*******************************************************************************
        *** Data type definitions
        ******************************************************************************/
        struct packed {
            /*! Version number which identifies parameter structure used to contain
            * parameter set.
            */
            uint16_t usedParameterStructVersion;

            /*********************************************
            * Group: General
            *********************************************/
            /*! Name of the drive, given by the engineer */
            char driveName[SPDF_DRIVE_NAME_LENGTH];

            /*! Specifies if the safe fieldbus is enabled. */
            uint8_t safeFieldbusActivation;

            /*! Specifies the the safe address. */
            uint16_t safeAddress;

            /*! Specifies if a parameter download via FSoE is used. */
            uint8_t fsoeDownload;

            /*********************************************
            * Group: Digital I/O
            *********************************************/
            /*! Defines if an acknowledge via the non-safe drive interface is
            * allowed. */
            uint8_t allowAcknowledgeViaDrive;

            /*! Defines which input is used as acknowledge input. */
            uint8_t acknowledgeConfiguredInput;

            /*! Defines if test pulses are expected on the related dual input. */
            uint8_t dualInputTestPulseDetection;

            /*! Defines the debounce filter time. */
            uint8_t dualInputFilterTime;

            /*! Defines the maximum expected distance between test pulses on the dual
            * inputs. In other words, when is the latest point the next test pulse has
            * to be detected. */
            uint16_t dualInputTestPulseDistance;

            /*! Define if test pulses on the safe digital outputs are performed. */
            uint8_t dualOutputTestPulseActivation;

            /*! Defines the safety function to be output via the dual output. */
            uint8_t dualOutputConfiguration[SPDF_NUMBER_OF_DUAL_OUTPUTS];

            /*********************************************
            * Group: Analog input
            *********************************************/

            /*! Analog input gain */
            int32_t analogInputaGain;

            /*! 16-bit value of analog input offset  */
            int16_t analogInputaOffset;

            /*! Analog input gain */
            int32_t analogInputbGain;

            /*! 16-bit value of analog input offset */
            int16_t analogInputbOffset;

            /*! The allowed error between both channels. If the value is zero, the
            * analog input feature is disabled. */
            uint32_t analogAllowedError;

            /*********************************************
            * Group: Encoder1
            *********************************************/

            /*! The encoder which is used as the primary encoder. */
            uint8_t encoderInterface;

            /*! The encoder resolution in increments per revolution. */
            uint32_t encoderResolution;

            /*! Number of multiturn bits. */
            uint8_t encoderMultiTurnBits;

            /*! Clock frequency of the encoder (Needed for Biss sniffing / reading) */
            uint8_t encoderClockFrequency;

            /*! Defines the timeout for the encoder
            * (Needed for BiSS sniffing / reading) */
            uint16_t encoderTimeout;

            /*! Specifies if a multiturn counting is done by the safety part. */
            uint8_t encoderMultiturnCounting;

            /*! Which information is provided via the second encoder interface */
            uint8_t encoderVerification;

            /*! The resolution of the encoder used for verification.
            * This number is not always a multiple of two! */
            uint32_t encoderVerificationResolution;

            /*! The number of multiturn bits of the encoder used for verification. */
            uint8_t encoderVerificationMultiturn;

            /*********************************************
            * Group: Encoder2 (Speed/Position)
            *********************************************/

            /*! Speed is computed over this time interval. The software will store the
            * position data over this time interval and compute the difference between
            * the selected entries.
            * The speed is then divided by the time selected. The time is given
            * in 0.001s. */
            uint8_t speedComputationTime;

            /*! The dual input which triggers the encoder position reset */
            uint8_t encoderResetInput;

            /*! Position that the drive returns directly after the encoder position
            * reset has been invoked. */
            uint32_t absolutePositionOnReset;

            /*! The allowed discrepancy between the primary and secondary position. */
            uint16_t encoderTestPositionDiscrepancy;

            /*! The allowed discrepancy between the primary and secondary speed. */
            uint16_t encoderTestSpeedDiscrepancy;

            /*! The allowed discrepancy time (for position and speed). */
            uint16_t encoderTestTime;

            /*! The numerator for the verification encoder data. */
            int16_t encoderVerificationNumerator;

            /*! the denominator for the verification encoder data. */
            uint16_t encoderVerificationDenominator;

            /*********************************************
            * Group: STO / SBC
            *********************************************/
            /*! Specifies the associated safe digital input used for activation of the
            * safety function. */
            uint8_t STOConfiguredInput;

            /*! Specifies the restart behavior for STO. */
            uint8_t STORestartBehavior;

            /*! Defines the time delay between brake engagement (t0) and STO
            * activation (t1).
            * This time delay allows the brake to close and be effective before
            * activating STO. */
            uint16_t t_PT_SBC;

            /*! Defines if a STO request requests the brake */
            uint8_t brakeWithSTO;

            /*********************************************
            * Group: SOS
            *********************************************/
            /*! Specifies the associated safe digital input used for activation of
            * the safety function. */
            uint8_t SOSConfiguredInput;

            /*! Initial delay (drive is given to slow down) before SOS supervision. */
            uint16_t t_D_SOS;

            /*! The limit within the speed is accepted as zero. */
            int32_t n_Zero_SOS;

            /*! The limit within the position is accepted. */
            uint32_t s_Zero_SOS;

            /*! SOS restart acknowledge behavior */
            uint8_t SOSRestartBehavior;

            /*********************************************
            * Group: SS1
            *********************************************/
            /*! Specifies the associated safe digital input used for activation of
            * the safety function. */
            uint8_t SS1ConfiguredInput;

            /*! The maximum time of the stop procedure. */
            uint16_t t_SS1;

            /*! Indicate whether the deceleration monitoring is enabled or not.
            * In other words: if enabled SS1-r is performed, else SS1-t */
            uint8_t decelerationMonitoring;

            /*! Initial delay (drive is given to decelerate) before SS1 supervision. */
            uint16_t t_D_SS1;

            /*! The time, the speed has to be within the limits before we activate
            * the final state (early activation). */
            uint16_t t_L_SS1;

            /*!  The limit for the deceleration. */
            int32_t a_SS1;

            /*!  The limit within the speed is accepted as zero. */
            int32_t n_Zero_SS1;

            /*********************************************
            * Group: SS2
            *********************************************/
            /*! Specifies the associated safe digital input used for activation
            * of the safety function. */
            uint8_t SS2ConfiguredInput;

            /*! The maximum time of the stop procedure. */
            uint16_t t_SS2;

            /*! Initial delay (drive is given to decelerate) before SS2 supervision. */
            uint16_t t_D_SS2;

            /*! The time, the speed has to be within the limits before we activate
            * the final state (early activation). */
            uint16_t t_L_SS2;

            /*!  The limit for the deceleration. */
            int32_t a_SS2;

            /*! The configured fault reaction. */
            uint32_t SS2LimitViolationReaction;

            /*********************************************
            * Group: SLS1, SLS2, SLS3, SLS4
            *********************************************/

            /*! Specifies the associated dual input used for activation of
            * the safety function. */
            uint8_t SLSConfiguredInput[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The maximum time for the deceleration. */
            uint16_t t_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! Initial delay before SLS supervision. */
            uint16_t t_D_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The time the speed has to be within the limits before we activate
            * the final state(early activation). */
            uint16_t t_L_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The limit for the deceleration. */
            int32_t a_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The limit within the speed is accepted. */
            int32_t n_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! Configurable fault reaction for SLS. */
            uint32_t SLSLimitViolationReaction[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*********************************************
            * Group: SMS
            *********************************************/
            /*! SMS speed maximum positive value (n_pos_max_SMS) */
            int32_t n_pos_max;

            /*! SMS speed maximum negative value (n_pos_min_SMS) */
            int32_t n_neg_max;

            /*! Limit violation reaction of the safety function */
            uint32_t SMSLimitViolationReaction;

            /*********************************************
            * Checksum
            *********************************************/
            /*! Parameter download file checksum */
            uint32_t checksum;
        }
    """

    def set_to_default(self) -> None:
        """
        Set all SRA parameters to the default values.
        """
        # SMM parameter file struct version.
        # 65 is compatible with SMM FW versions from v0.65 to v1.0
        # 515 [0x02, 0x03] is compatible with SMM FW versions from v2.3 and above
        self.usedParameterStructVersion = 65

        # GroupL General
        self.driveName = bytes('Not Defined', encoding='utf-8')
        self.safeFieldbusActivation = State.DISABLE
        self.safeAddress = 1
        self.fsoeDownload = State.DISABLE

        # Group: Digital I/O
        self.allowAcknowledgeViaDrive = State.ENABLE
        self.acknowledgeConfiguredInput = \
            InputSource.INPUT_SOURCE_NONE
        self.dualInputTestPulseDetection = \
            InputPulseActive.INPUT_PULSE_ACTIVE_NONE
        self.dualInputFilterTime = 4
        self.dualInputTestPulseDistance = 1000
        self.dualOutputTestPulseActivation = \
            OutputPulseActive.OUTPUT_PULSE_ACTIVE_NONE
        self.dualOutputConfiguration = [
            OutputSource.OUTPUT_SOURCE_OUTPUT_UNUSED,
            OutputSource.OUTPUT_SOURCE_OUTPUT_UNUSED]

        # Group: Analog input
        self.analogInputaGain = 0
        self.analogInputaOffset = 0
        self.analogInputbGain = 0
        self.analogInputbOffset = 0
        self.analogAllowedError = 0

        # Group: Encoder1
        self.encoderInterface = \
            EncoderInterface.ENCODERIF_NONE
        self.encoderResolution = 524288
        self.encoderMultiTurnBits = 0
        self.encoderClockFrequency = 0
        self.encoderTimeout = 36
        self.encoderMultiturnCounting = State.DISABLE
        self.encoderVerification = \
            EncoderVerification.ENCODER_VERIFICATION_NONE
        self.encoderVerificationResolution = 524288
        self.encoderVerificationMultiturn = 0

        # Group: Encoder2 (Speed/Position)
        self.speedComputationTime = 4
        self.encoderResetInput = \
            InputSource.INPUT_SOURCE_NONE
        self.absolutePositionOnReset = 0
        self.encoderTestPositionDiscrepancy = 100
        self.encoderTestSpeedDiscrepancy = 100
        self.encoderTestTime = 200
        self.encoderVerificationNumerator = 1
        self.encoderVerificationDenominator = 1

        # Group: STO / SBC
        self.STOConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.STORestartBehavior = ResAckBehavior.AUTOMATIC_RESTART
        self.t_PT_SBC = 200
        self.brakeWithSTO = State.ENABLE

        # Group: SOS
        self.SOSConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.t_D_SOS = 200
        self.n_Zero_SOS = 20
        self.s_Zero_SOS = 100
        self.SOSRestartBehavior = ResAckBehavior.AUTOMATIC_RESTART

        # Group: SS1
        self.SS1ConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.t_SS1 = 1000
        self.decelerationMonitoring = State.DISABLE
        self.t_D_SS1 = 20
        self.t_L_SS1 = 20
        self.a_SS1 = 0
        self.n_Zero_SS1 = 10

        # Group: SS2
        self.SS2ConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.t_SS2 = 1000
        self.t_D_SS2 = 20
        self.t_L_SS2 = 20
        self.a_SS2 = 0
        self.SS2LimitViolationReaction = LimitViolationReaction.STO

        # Group: SLS1, SLS2, SLS3, SLS4
        self.SLSConfiguredInput = [InputSource.INPUT_SOURCE_NONE,
                                   InputSource.INPUT_SOURCE_NONE,
                                   InputSource.INPUT_SOURCE_NONE,
                                   InputSource.INPUT_SOURCE_NONE]
        self.t_SLS = [200, 200, 200, 200]
        self.t_D_SLS = [20, 20, 20, 20]
        self.t_L_SLS = [20, 20, 20, 20]
        self.a_SLS = [0, 0, 0, 0]
        self.n_SLS = [1, 1, 1, 1]
        self.SLSLimitViolationReaction = [LimitViolationReaction.STO,
                                          LimitViolationReaction.STO,
                                          LimitViolationReaction.STO,
                                          LimitViolationReaction.STO]

        # Group: SMS
        self.n_pos_max = 0
        self.n_neg_max = 0
        self.SMSLimitViolationReaction = LimitViolationReaction.STO

    def calc_crc(self):
        """
        Function to calculate CRC checksum of the SMM parameter file.
        It updates the 32bit CRC object of the file if on the call.
        """
        self.checksum = calcCRC32(list(self.pack()),
                                self.sizeof() - 4)

class SmmLW2ParametersFilePack(cstruct.MemCStruct):
    __byte_order__ = cstruct.LITTLE_ENDIAN

    # def __init__(self) -> None:
    #     super().__init__()
    #     print(f'Initializing SMM LW 2 Parameters File Pack')

    __def__ = """
        /*******************************************************************************
        *** Global definitions
        ******************************************************************************/
        /*! Safety Parameter Download File (SPDF) : The drive name length */
        #define SPDF_DRIVE_NAME_LENGTH          24

        /*! The number of digital outputs */
        #define SPDF_NUMBER_OF_DUAL_OUTPUTS     2

        /*! The number of digital outputs */
        #define SPDF_NUMBER_OF_SLS_INSTANCES    4

        /*******************************************************************************
        *** SMM LW2 Data type definitions
        ******************************************************************************/
        struct packed {
            /*! Version number which identifies parameter structure used to contain
            * parameter set.
            */
            uint16_t usedParameterStructVersion;

            /*********************************************
            * Group: General
            *********************************************/
            /*! Name of the drive, given by the engineer */
            char driveName[SPDF_DRIVE_NAME_LENGTH];

            /*! Specifies if the safe fieldbus is enabled. */
            uint8_t safeFieldbusActivation;

            /*! Specifies the the safe address. */
            uint16_t safeAddress;

            /*! Specifies if a parameter download via FSoE is used. */
            uint8_t fsoeDownload;

            /*********************************************
            * Group: Digital I/O
            *********************************************/
            /*! Defines if an acknowledge via the non-safe drive interface is
            * allowed. */
            uint8_t allowAcknowledgeViaDrive;

            /*! Defines which input is used as acknowledge input. */
            uint8_t acknowledgeConfiguredInput;

            /*! Defines if test pulses are expected on the related dual input. */
            uint8_t dualInputTestPulseDetection;

            /*! Defines the debounce filter time. */
            uint8_t dualInputFilterTime;

            /*! Defines the maximum expected distance between test pulses on the dual
            * inputs. In other words, when is the latest point the next test pulse has
            * to be detected. */
            uint16_t dualInputTestPulseDistance;

            /*! Define if test pulses on the safe digital outputs are performed. */
            uint8_t dualOutputTestPulseActivation;

            /*! Defines the safety function to be output via the dual output. */
            uint8_t dualOutputConfiguration[SPDF_NUMBER_OF_DUAL_OUTPUTS];

            /*********************************************
            * Group: Analog input
            *********************************************/

            /*! Analog input gain */
            int32_t analogInputaGain;

            /*! 16-bit value of analog input offset  */
            int16_t analogInputaOffset;

            /*! Analog input gain */
            int32_t analogInputbGain;

            /*! 16-bit value of analog input offset */
            int16_t analogInputbOffset;

            /*! The allowed error between both channels. If the value is zero, the
            * analog input feature is disabled. */
            uint32_t analogAllowedError;

            /*! TODO */
            uint8_t analogInputFilterTime;

            /*********************************************
            * Group: Encoder1
            *********************************************/

            /*! The encoder which is used as the primary encoder. */
            uint8_t encoderInterface;

            /*! The encoder resolution in increments per revolution. */
            uint32_t encoderResolution;

            /*! Number of multiturn bits. */
            uint8_t encoderMultiTurnBits;

            /*! Clock frequency of the encoder (Needed for Biss sniffing / reading) */
            uint8_t encoderClockFrequency;

            /*! Defines the timeout for the encoder
            * (Needed for BiSS sniffing / reading) */
            uint16_t encoderTimeout;

            /*! Specifies if a multiturn counting is done by the safety part. */
            uint8_t encoderMultiturnCounting;

            /*! Which information is provided via the second encoder interface */
            uint8_t encoderVerification;

            /*! The resolution of the encoder used for verification.
            * This number is not always a multiple of two! */
            uint32_t encoderVerificationResolution;

            /*! The number of multiturn bits of the encoder used for verification. */
            uint8_t encoderVerificationMultiturn;

            /* TODO */
            uint8_t is_primary_encoder_on_motor_side; // 0: encoder is on the motor side, 1: encoder is on the load side

            /*********************************************
            * Group: Encoder2 (Speed/Position)
            *********************************************/

            /*! Speed is computed over this time interval. The software will store the
            * position data over this time interval and compute the difference between
            * the selected entries.
            * The speed is then divided by the time selected. The time is given
            * in 0.001s. */
            uint8_t speedComputationTime;

            /*! The dual input which triggers the encoder position reset */
            uint8_t encoderResetInput;

            /*! Position that the drive returns directly after the encoder position
            * reset has been invoked. */
            uint32_t absolutePositionOnReset;

            /*! The allowed discrepancy between the primary and secondary position. */
            uint16_t encoderTestPositionDiscrepancy;

            /*! The allowed discrepancy between the primary and secondary speed. */
            uint16_t encoderTestSpeedDiscrepancy;

            /*! The allowed discrepancy time (for position and speed). */
            uint16_t encoderTestTime;

            /*! The numerator for the verification encoder data. */
            int16_t encoderVerificationNumerator;

            /*! the denominator for the verification encoder data. */
            uint16_t encoderVerificationDenominator;

            /*! The encoder polarity. */
            uint8_t system_polarity; // 0: normal, 1: inverted

            /*********************************************
            * Group: Motor
            *********************************************/

            /*! TODO */
            uint32_t motor_constant; // Motor constant in uNm/A

            /*! TODO */
            uint8_t current_filter_time; // Current filter time in ms

            /*! TODO */
            uint8_t number_of_poles; // Number of poles

            /*! TODO */
            int16_t commutation_offset; // Commutation offset in electrical degrees

            /*********************************************
            * Group: STO / SBC
            *********************************************/
            /*! Specifies the associated safe digital input used for activation of the
            * safety function. */
            uint8_t STOConfiguredInput;

            /*! Specifies the restart behavior for STO. */
            uint8_t STORestartBehavior;

            /*! Defines the time delay between brake engagement (t0) and STO
            * activation (t1).
            * This time delay allows the brake to close and be effective before
            * activating STO. */
            uint16_t t_PT_SBC;

            /*! Defines if a STO request requests the brake */
            uint8_t brakeWithSTO;

            /*********************************************
            * Group: SOS
            *********************************************/
            /*! Specifies the associated safe digital input used for activation of
            * the safety function. */
            uint8_t SOSConfiguredInput;

            /*! Initial delay (drive is given to slow down) before SOS supervision. */
            uint16_t t_D_SOS;

            /*! The limit within the speed is accepted as zero. */
            int32_t n_Zero_SOS;

            /*! The limit within the position is accepted. */
            uint32_t s_Zero_SOS;

            /*! SOS restart acknowledge behavior */
            uint8_t SOSRestartBehavior;

            /*********************************************
            * Group: SS1
            *********************************************/
            /*! Specifies the associated safe digital input used for activation of
            * the safety function. */
            uint8_t SS1ConfiguredInput;

            /*! The maximum time of the stop procedure. */
            uint16_t t_SS1;

            /*! Indicate whether the deceleration monitoring is enabled or not.
            * In other words: if enabled SS1-r is performed, else SS1-t */
            uint8_t decelerationMonitoring;

            /*! Initial delay (drive is given to decelerate) before SS1 supervision. */
            uint16_t t_D_SS1;

            /*! The time, the speed has to be within the limits before we activate
            * the final state (early activation). */
            uint16_t t_L_SS1;

            /*!  The limit for the deceleration. */
            int32_t a_SS1;

            /*!  The limit within the speed is accepted as zero. */
            int32_t n_Zero_SS1;

            /*********************************************
            * Group: SS2
            *********************************************/
            /*! Specifies the associated safe digital input used for activation
            * of the safety function. */
            uint8_t SS2ConfiguredInput;

            /*! The maximum time of the stop procedure. */
            uint16_t t_SS2;

            /*! Initial delay (drive is given to decelerate) before SS2 supervision. */
            uint16_t t_D_SS2;

            /*! The time, the speed has to be within the limits before we activate
            * the final state (early activation). */
            uint16_t t_L_SS2;

            /*!  The limit for the deceleration. */
            int32_t a_SS2;

            /*! The configured fault reaction. */
            uint32_t SS2LimitViolationReaction;

            /*********************************************
            * Group: SLS1, SLS2, SLS3, SLS4
            *********************************************/

            /*! Specifies the associated dual input used for activation of
            * the safety function. */
            uint8_t SLSConfiguredInput[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The maximum time for the deceleration. */
            uint16_t t_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! Initial delay before SLS supervision. */
            uint16_t t_D_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The time the speed has to be within the limits before we activate
            * the final state(early activation). */
            uint16_t t_L_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The limit for the deceleration. */
            int32_t a_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! The limit within the speed is accepted. */
            int32_t n_SLS[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*! Configurable fault reaction for SLS. */
            uint32_t SLSLimitViolationReaction[SPDF_NUMBER_OF_SLS_INSTANCES];

            /*********************************************
            * Group: SMS
            *********************************************/
            /*! SMS speed maximum positive value (n_pos_max_SMS) */
            int32_t n_pos_max;

            /*! SMS speed maximum negative value (n_pos_min_SMS) */
            int32_t n_neg_max;

            /*! Limit violation reaction of the safety function */
            uint32_t SMSLimitViolationReaction;

            /*********************************************
            * Group: SLT
            *********************************************/
            /*! TODO */
            uint8_t SLTConfiguredInput;

            /*! TODO */
            uint8_t SLTTorqueSource;

            /*! TODO */
            int16_t f_PosLim_SLT;

            /*! TODO */
            int16_t f_NegLimit_SLT;

            /*! TODO */
            uint32_t SLTLimitViolationReaction;

            /*********************************************
            * Checksum
            *********************************************/
            /*! Parameter download file checksum */
            uint32_t checksum;
        }
    """


    def set_to_default(self) -> None:
        """
        Set all SRA parameters to the default values.
        """
        # SMM parameter file struct version.
        # 65 is compatible with SMM FW versions from v0.65 to v1.0
        # 515 [0x02, 0x03] is compatible with SMM FW versions from v2.3 and above
        self.usedParameterStructVersion = 515 # 0x0203

        # GroupL General
        self.driveName = bytes('Not Defined', encoding='utf-8')
        self.safeFieldbusActivation = State.DISABLE
        self.safeAddress = 1
        self.fsoeDownload = State.DISABLE

        # Group: Digital I/O
        self.allowAcknowledgeViaDrive = State.ENABLE
        self.acknowledgeConfiguredInput = \
            InputSource.INPUT_SOURCE_NONE
        self.dualInputTestPulseDetection = \
            InputPulseActive.INPUT_PULSE_ACTIVE_NONE
        self.dualInputFilterTime = 4
        self.dualInputTestPulseDistance = 1000
        self.dualOutputTestPulseActivation = \
            OutputPulseActive.OUTPUT_PULSE_ACTIVE_NONE
        self.dualOutputConfiguration = [
            OutputSource.OUTPUT_SOURCE_OUTPUT_UNUSED,
            OutputSource.OUTPUT_SOURCE_OUTPUT_UNUSED]

        # Group: Analog input
        self.analogInputaGain = 0
        self.analogInputaOffset = 0
        self.analogInputbGain = 0
        self.analogInputbOffset = 0
        self.analogAllowedError = 0
        self.analogInputFilterTime = 0

        # Group: Encoder1
        self.encoderInterface = \
            EncoderInterface.ENCODERIF_NONE
        self.encoderResolution = 524288
        self.encoderMultiTurnBits = 0
        self.encoderClockFrequency = 0
        self.encoderTimeout = 36
        self.encoderMultiturnCounting = State.DISABLE
        self.encoderVerification = \
            EncoderVerification.ENCODER_VERIFICATION_NONE
        self.encoderVerificationResolution = 524288
        self.encoderVerificationMultiturn = 0
        self.is_primary_encoder_on_motor_side = 0

        # Group: Encoder2 (Speed/Position)
        self.speedComputationTime = 4
        self.encoderResetInput = \
            InputSource.INPUT_SOURCE_NONE
        self.absolutePositionOnReset = 0
        self.encoderTestPositionDiscrepancy = 100
        self.encoderTestSpeedDiscrepancy = 100
        self.encoderTestTime = 200
        self.encoderVerificationNumerator = 1
        self.encoderVerificationDenominator = 1
        self.system_polarity = 0

        # Group: Motor
        self.motor_constant = 0
        self.current_filter_time = 100
        self.number_of_poles = 1
        self.commutation_offset = 0

        # Group: STO / SBC
        self.STOConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.STORestartBehavior = ResAckBehavior.AUTOMATIC_RESTART
        self.t_PT_SBC = 200
        self.brakeWithSTO = State.ENABLE

        # Group: SOS
        self.SOSConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.t_D_SOS = 200
        self.n_Zero_SOS = 20
        self.s_Zero_SOS = 100
        self.SOSRestartBehavior = ResAckBehavior.AUTOMATIC_RESTART

        # Group: SS1
        self.SS1ConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.t_SS1 = 1000
        self.decelerationMonitoring = State.DISABLE
        self.t_D_SS1 = 20
        self.t_L_SS1 = 20
        self.a_SS1 = 0
        self.n_Zero_SS1 = 10

        # Group: SS2
        self.SS2ConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.t_SS2 = 1000
        self.t_D_SS2 = 20
        self.t_L_SS2 = 20
        self.a_SS2 = 0
        self.SS2LimitViolationReaction = LimitViolationReaction.STO

        # Group: SLS1, SLS2, SLS3, SLS4
        self.SLSConfiguredInput = [InputSource.INPUT_SOURCE_NONE,
                                   InputSource.INPUT_SOURCE_NONE,
                                   InputSource.INPUT_SOURCE_NONE,
                                   InputSource.INPUT_SOURCE_NONE]
        self.t_SLS = [200, 200, 200, 200]
        self.t_D_SLS = [20, 20, 20, 20]
        self.t_L_SLS = [20, 20, 20, 20]
        self.a_SLS = [0, 0, 0, 0]
        self.n_SLS = [1, 1, 1, 1]
        self.SLSLimitViolationReaction = [LimitViolationReaction.STO,
                                          LimitViolationReaction.STO,
                                          LimitViolationReaction.STO,
                                          LimitViolationReaction.STO]

        # Group: SMS
        self.n_pos_max = 0
        self.n_neg_max = 0
        self.SMSLimitViolationReaction = LimitViolationReaction.STO

        # Group: SLT
        self.SLTConfiguredInput = InputSource.INPUT_SOURCE_NONE
        self.SLTTorqueSource = 0
        self.f_PosLim_SLT = 0
        self.f_NegLimit_SLT = 0
        self.SLTLimitViolationReaction = LimitViolationReaction.STO

    def calc_crc(self):
        """
        Function to calculate CRC checksum of the SMM parameter file.
        It updates the 32bit CRC object of the file if on the call.
        """
        self.checksum = calcCRC32(list(self.pack()),
                                self.sizeof() - 4)

    def load_csv_file(self, path_to_file):
        """
        Load SRA values from a .csv file to the parameter file object.
        """
        # TODO: Implement CSV file loading functionality
        pass
