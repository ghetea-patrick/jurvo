#ifndef JURVO_RJP_H
#define JURVO_RJP_H

#include <Arduino.h>
#include <Servo.h>
#include <stdint.h>

#ifndef JURVO_RJP_DEFAULT_BAUD_RATE
#define JURVO_RJP_DEFAULT_BAUD_RATE 115200UL
#endif

#ifndef JURVO_RJP_DEFAULT_PIP_CENTIDEGREES
#define JURVO_RJP_DEFAULT_PIP_CENTIDEGREES 100UL
#endif

#ifndef JURVO_RJP_MAX_SERVOS
#define JURVO_RJP_MAX_SERVOS 8
#endif

#ifndef JURVO_RJP_MAX_FUNCTIONS
#define JURVO_RJP_MAX_FUNCTIONS 8
#endif

#ifndef JURVO_RJP_MAX_MACROS
#define JURVO_RJP_MAX_MACROS 8
#endif

#ifndef JURVO_RJP_MAX_NAME_LENGTH
#define JURVO_RJP_MAX_NAME_LENGTH 16
#endif

#ifndef JURVO_RJP_MAX_QUEUED_COMMANDS
#define JURVO_RJP_MAX_QUEUED_COMMANDS 8
#endif

#ifndef JURVO_RJP_MAX_INPUT_PER_RUNTIME
#define JURVO_RJP_MAX_INPUT_PER_RUNTIME 32
#endif

#ifndef JURVO_RJP_COMMAND_TIMEOUT_MS
#define JURVO_RJP_COMMAND_TIMEOUT_MS 1000UL
#endif

#if JURVO_RJP_DEFAULT_PIP_CENTIDEGREES < 1 || JURVO_RJP_DEFAULT_PIP_CENTIDEGREES > 99999
#error JURVO_RJP_DEFAULT_PIP_CENTIDEGREES_must_be_between_1_and_99999
#endif

#if JURVO_RJP_MAX_SERVOS < 1 || JURVO_RJP_MAX_SERVOS > 255
#error JURVO_RJP_MAX_SERVOS_must_be_between_1_and_255
#endif

#if JURVO_RJP_MAX_FUNCTIONS < 1 || JURVO_RJP_MAX_FUNCTIONS > 255
#error JURVO_RJP_MAX_FUNCTIONS_must_be_between_1_and_255
#endif

#if JURVO_RJP_MAX_MACROS < 1 || JURVO_RJP_MAX_MACROS > 255
#error JURVO_RJP_MAX_MACROS_must_be_between_1_and_255
#endif

#if JURVO_RJP_MAX_NAME_LENGTH < 7 || JURVO_RJP_MAX_NAME_LENGTH > 32
#error JURVO_RJP_MAX_NAME_LENGTH_must_be_between_7_and_32
#endif

#if JURVO_RJP_MAX_QUEUED_COMMANDS < 1 || JURVO_RJP_MAX_QUEUED_COMMANDS > 255
#error JURVO_RJP_MAX_QUEUED_COMMANDS_must_be_between_1_and_255
#endif

#if JURVO_RJP_MAX_INPUT_PER_RUNTIME < 1 || JURVO_RJP_MAX_INPUT_PER_RUNTIME > 255
#error JURVO_RJP_MAX_INPUT_PER_RUNTIME_must_be_between_1_and_255
#endif

#if JURVO_RJP_COMMAND_TIMEOUT_MS > 2147483647UL
#error JURVO_RJP_COMMAND_TIMEOUT_MS_must_not_exceed_2147483647
#endif

namespace Jurvo
{

    class RJP
    {
    public:
        typedef uint32_t Angle;
        typedef bool (*FunctionCallback)(int32_t value, void *context);

        static const uint8_t VersionMajor = 1;
        static const uint8_t VersionMinor = 0;
        static const uint8_t VersionPatch = 0;
        static const uint32_t DefaultBaudRate = JURVO_RJP_DEFAULT_BAUD_RATE;
        static const Angle AngleScale = 100UL;
        static const Angle DefaultPip = JURVO_RJP_DEFAULT_PIP_CENTIDEGREES;
        static const uint8_t MaxServos = JURVO_RJP_MAX_SERVOS;
        static const uint8_t MaxFunctions = JURVO_RJP_MAX_FUNCTIONS;
        static const uint8_t MaxMacros = JURVO_RJP_MAX_MACROS;
        static const uint8_t MaxNameLength = JURVO_RJP_MAX_NAME_LENGTH;
        static const uint8_t MaxQueuedCommands = JURVO_RJP_MAX_QUEUED_COMMANDS;

        enum ErrorCode : int16_t
        {
            ErrorSyntax = -101,
            ErrorEmptyCommand = -102,
            ErrorUnknownServo = -103,
            ErrorUnknownFunction = -104,
            ErrorUnknownMacro = -105,
            ErrorInvalidIdentifier = -106,
            ErrorNameTooLong = -107,
            ErrorInvalidNumber = -108,
            ErrorNumberOverflow = -109,
            ErrorAngleOutOfRange = -110,
            ErrorInvalidStep = -111,
            ErrorInvalidDelay = -112,
            ErrorFunctionInput = -113,
            ErrorFunctionRejected = -114,
            ErrorRegistryFull = -115,
            ErrorDuplicateIdentifier = -116,
            ErrorInvalidConfiguration = -117,
            ErrorServoAttach = -118,
            ErrorQueueFull = -119,
            ErrorNoServos = -120,
            ErrorInvalidAttribute = -121,
            ErrorMacroConflict = -122,
            ErrorDuplicatePin = -123,
            ErrorCommandTimeout = -124,
            ErrorInvalidDirection = -125,
            ErrorInvalidPip = -126,
            ErrorInvalidRelativeAmount = -127,
            ErrorInvalidMacroAmount = -128
        };

        RJP();
        RJP(const RJP &) = delete;
        RJP &operator=(const RJP &) = delete;

        void setup(uint32_t baudRate = DefaultBaudRate);
        void begin(Stream &serialPort);
        void runtime();

        bool newServo(const char *name, uint8_t pin, Angle minimum, Angle between, Angle maximum, uint16_t minimumPulseUs = 544, uint16_t maximumPulseUs = 2400);
        bool newServo(const char *name, uint8_t pin, Angle minimum, Angle between, Angle maximum, uint16_t minimumPulseUs, uint16_t maximumPulseUs, Angle pip);
        bool newFunction(const char *name, int32_t defaultValue, FunctionCallback callback, void *context = nullptr);
        bool newMacro(const char *name, int32_t amount, bool inPip = false);

        bool setDefaultPip(Angle pip);
        bool setServoPip(const char *name, Angle pip);

        Angle defaultPip() const;
        Angle servoPip(const char *name) const;
        uint8_t servoCount() const;
        uint8_t functionCount() const;
        uint8_t macroCount() const;
        int16_t lastError() const;

        static Angle degree(float value);
        static int32_t delta(float value);

    private:
        enum ParserState : uint8_t
        {
            StateIdle,
            StateDiscard,
            StateQueryStart,
            StateQueryServoName,
            StateQueryDollarEnd,
            StateQueryFunctionEnd,
            StateQueryAttributeStart,
            StateQueryAttribute,
            StateFunctionName,
            StateFunctionNumber,
            StateAbsoluteStart,
            StateAbsoluteNumber,
            StateAbsoluteWord,
            StateAbsoluteServoStart,
            StateAbsoluteServoName,
            StateAbsoluteEnd,
            StateRelativeAngleStart,
            StateRelativeAngleNumber,
            StateRelativeServoStart,
            StateRelativeServoName,
            StateRelativeAfterTarget,
            StateRelativeDirectionStart,
            StateRelativeDirectionValue,
            StateRelativePipCount,
            StateRelativeCommandEnd,
            StateRelativeMacroStart,
            StateRelativeMacroName,
            StateRelativeAfterMacro
        };

        enum TargetKind : uint8_t
        {
            TargetAbsolute,
            TargetMinimum,
            TargetBetween,
            TargetMaximum
        };

        enum RelativeKind : uint8_t
        {
            RelativeDegrees,
            RelativePips
        };

        enum JobType : uint8_t
        {
            JobMotion,
            JobFunction,
            JobServoAttribute,
            JobServoList,
            JobFunctionList
        };

        struct ServoEntry
        {
            Servo driver;
            char name[JURVO_RJP_MAX_NAME_LENGTH + 1];
            Angle minimum;
            Angle between;
            Angle maximum;
            Angle current;
            Angle pip;
            uint8_t pin;
            uint16_t minimumPulseUs;
            uint16_t maximumPulseUs;
            bool attached;
        };

        struct FunctionEntry
        {
            char name[JURVO_RJP_MAX_NAME_LENGTH + 1];
            int32_t defaultValue;
            FunctionCallback callback;
            void *context;
        };

        struct MacroEntry
        {
            char name[JURVO_RJP_MAX_NAME_LENGTH + 1];
            int32_t amount;
            bool inPip;
        };

        struct NumberAccumulator
        {
            uint32_t whole;
            uint8_t wholeDigits;
            uint8_t fraction;
            uint8_t fractionDigits;
            bool decimalPoint;
        };

        struct Command
        {
            JobType type;
            bool allServos;
            bool relative;
            uint8_t servoIndex;
            TargetKind targetKind;
            Angle angle;
            RelativeKind relativeKind;
            int32_t relativeAmount;
            uint8_t functionIndex;
            int32_t functionValue;
            uint8_t queryAttribute;
        };

        Stream *stream_;
        ServoEntry servos_[JURVO_RJP_MAX_SERVOS];
        FunctionEntry functions_[JURVO_RJP_MAX_FUNCTIONS];
        MacroEntry macros_[JURVO_RJP_MAX_MACROS];
        Command queue_[JURVO_RJP_MAX_QUEUED_COMMANDS];
        Command activeCommand_;

        uint8_t servoCount_;
        uint8_t functionCount_;
        uint8_t macroCount_;
        uint8_t queueHead_;
        uint8_t queueTail_;
        uint8_t queueCount_;
        Angle defaultPip_;
        int16_t lastError_;
        uint32_t parserLastByteAt_;

        ParserState parserState_;
        TargetKind parsedTargetKind_;
        Angle parsedAngle_;
        bool parsedRelativeAngleSpecified_;
        bool parsedAllServos_;
        uint8_t parsedServoIndex_;
        bool parsedRelativeNegative_;
        RelativeKind parsedRelativeKind_;
        int32_t parsedRelativeAmount_;
        uint32_t parsedPipMagnitude_;
        uint8_t parsedPipDigits_;
        char nameBuffer_[JURVO_RJP_MAX_NAME_LENGTH + 1];
        uint8_t nameLength_;
        char tokenBuffer_[JURVO_RJP_MAX_NAME_LENGTH + 1];
        uint8_t tokenLength_;
        NumberAccumulator number_;
        uint32_t functionMagnitude_;
        uint8_t functionDigits_;
        bool functionNegative_;
        bool functionSignSeen_;
        int32_t parsedFunctionValue_;
        uint8_t queryTargetKind_;
        uint8_t queryAttribute_;

        bool activeCommandValid_;

        void consume(char value);
        void resetParser();
        void resetMovementParse();
        void reject(int16_t error, char current);
        void emitError(int16_t error);
        void reportConfigurationError(int16_t error);
        bool enqueue(const Command &command);
        void enqueueParsedFunction(bool useDefault);
        void finishAbsoluteCommand();
        void finishRelativeCommand(RelativeKind kind, int32_t amount);
        void finishMacroCommand();
        void finishQuery(uint8_t attribute);
        void finishServoListQuery();
        void finishFunctionListQuery();
        void serviceQueue();
        bool calculateTarget(uint8_t servoIndex, const Command &command, Angle &target) const;
        void writeServoAngle(uint8_t servoIndex, Angle angle);
        Angle targetForServo(uint8_t servoIndex, TargetKind kind, Angle absolute) const;
        void printAngle(Angle angle);
        void printUnsigned(uint32_t value);

        int16_t findServo(const char *name) const;
        int16_t findFunction(const char *name) const;
        int16_t findMacro(const char *name) const;
        bool validateIdentifier(const char *source, char *destination, bool functionName) const;

        void clearNumber();
        int16_t appendNumberDigit(char value, bool allowDecimal);
        int16_t appendNumberPoint();
        bool finishAngleNumber(Angle &result) const;
        void resetFunctionNumber();
        bool appendFunctionNumber(char value);
        bool finishFunctionNumber(int32_t &result) const;
        bool appendPipDigit(char value);
        bool finishPipCount(int32_t &result) const;

        void startToken(char value);
        bool appendToken(char value);
        void startName(char value);
        bool appendName(char value);
        void processRelativeSuffix(char value);
        void finishFunctionNameAndReprocess(char value);
    };

}

#endif
