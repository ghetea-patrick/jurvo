#ifndef JURVO_AJP_H
#define JURVO_AJP_H

#include <Arduino.h>
#include <Servo.h>
#include <stdint.h>

#ifndef JURVO_AJP_DEFAULT_BAUD_RATE
#define JURVO_AJP_DEFAULT_BAUD_RATE 115200UL
#endif

#ifndef JURVO_AJP_DEFAULT_STEP_CENTIDEGREES
#define JURVO_AJP_DEFAULT_STEP_CENTIDEGREES 100UL
#endif

#ifndef JURVO_AJP_DEFAULT_DELAY_MS
#define JURVO_AJP_DEFAULT_DELAY_MS 20UL
#endif

#ifndef JURVO_AJP_MAX_SERVOS
#define JURVO_AJP_MAX_SERVOS 8
#endif

#ifndef JURVO_AJP_MAX_FUNCTIONS
#define JURVO_AJP_MAX_FUNCTIONS 8
#endif

#ifndef JURVO_AJP_MAX_MACROS
#define JURVO_AJP_MAX_MACROS 8
#endif

#ifndef JURVO_AJP_MAX_NAME_LENGTH
#define JURVO_AJP_MAX_NAME_LENGTH 16
#endif

#ifndef JURVO_AJP_MAX_QUEUED_COMMANDS
#define JURVO_AJP_MAX_QUEUED_COMMANDS 8
#endif

#ifndef JURVO_AJP_MAX_INPUT_PER_RUNTIME
#define JURVO_AJP_MAX_INPUT_PER_RUNTIME 32
#endif

#ifndef JURVO_AJP_COMMAND_TIMEOUT_MS
#define JURVO_AJP_COMMAND_TIMEOUT_MS 1000UL
#endif

#if JURVO_AJP_DEFAULT_STEP_CENTIDEGREES < 1 || JURVO_AJP_DEFAULT_STEP_CENTIDEGREES > 99999
#error JURVO_AJP_DEFAULT_STEP_CENTIDEGREES_must_be_between_1_and_99999
#endif

#if JURVO_AJP_DEFAULT_DELAY_MS > 2147483647UL
#error JURVO_AJP_DEFAULT_DELAY_MS_must_not_exceed_2147483647
#endif

#if JURVO_AJP_MAX_SERVOS < 1 || JURVO_AJP_MAX_SERVOS > 255
#error JURVO_AJP_MAX_SERVOS_must_be_between_1_and_255
#endif

#if JURVO_AJP_MAX_FUNCTIONS < 1 || JURVO_AJP_MAX_FUNCTIONS > 255
#error JURVO_AJP_MAX_FUNCTIONS_must_be_between_1_and_255
#endif

#if JURVO_AJP_MAX_MACROS < 1 || JURVO_AJP_MAX_MACROS > 255
#error JURVO_AJP_MAX_MACROS_must_be_between_1_and_255
#endif

#if JURVO_AJP_MAX_NAME_LENGTH < 7 || JURVO_AJP_MAX_NAME_LENGTH > 32
#error JURVO_AJP_MAX_NAME_LENGTH_must_be_between_7_and_32
#endif

#if JURVO_AJP_MAX_QUEUED_COMMANDS < 1 || JURVO_AJP_MAX_QUEUED_COMMANDS > 255
#error JURVO_AJP_MAX_QUEUED_COMMANDS_must_be_between_1_and_255
#endif

#if JURVO_AJP_MAX_INPUT_PER_RUNTIME < 1 || JURVO_AJP_MAX_INPUT_PER_RUNTIME > 255
#error JURVO_AJP_MAX_INPUT_PER_RUNTIME_must_be_between_1_and_255
#endif

#if JURVO_AJP_COMMAND_TIMEOUT_MS > 2147483647UL
#error JURVO_AJP_COMMAND_TIMEOUT_MS_must_not_exceed_2147483647
#endif

namespace Jurvo
{

    class AJP
    {
    public:
        typedef uint32_t Angle;
        typedef bool (*FunctionCallback)(int32_t value, void *context);

        static const uint8_t VersionMajor = 1;
        static const uint8_t VersionMinor = 0;
        static const uint8_t VersionPatch = 0;
        static const uint32_t DefaultBaudRate = JURVO_AJP_DEFAULT_BAUD_RATE;
        static const Angle AngleScale = 100UL;
        static const uint8_t MaxServos = JURVO_AJP_MAX_SERVOS;
        static const uint8_t MaxFunctions = JURVO_AJP_MAX_FUNCTIONS;
        static const uint8_t MaxMacros = JURVO_AJP_MAX_MACROS;
        static const uint8_t MaxNameLength = JURVO_AJP_MAX_NAME_LENGTH;
        static const uint8_t MaxQueuedCommands = JURVO_AJP_MAX_QUEUED_COMMANDS;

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
            ErrorCommandTimeout = -124
        };

        AJP();
        AJP(const AJP &) = delete;
        AJP &operator=(const AJP &) = delete;

        void setup(uint32_t baudRate = DefaultBaudRate);
        void begin(Stream &serialPort);
        void runtime();

        bool newServo(const char *name, uint8_t pin, Angle minimum, Angle between, Angle maximum, uint16_t minimumPulseUs = 544, uint16_t maximumPulseUs = 2400);
        bool newFunction(const char *name, int32_t defaultValue, FunctionCallback callback, void *context = nullptr);
        bool newMacro(const char *name, Angle step, uint32_t delayMs);

        bool setDefaultStep(Angle step);
        bool setDefaultDelay(uint32_t delayMs);

        Angle defaultStep() const;
        uint32_t defaultDelay() const;
        uint8_t servoCount() const;
        uint8_t functionCount() const;
        uint8_t macroCount() const;
        int16_t lastError() const;

        static Angle degree(float value);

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
            StateMoveAngleStart,
            StateMoveAngleNumber,
            StateMoveAngleWord,
            StateMoveServoStart,
            StateMoveServoName,
            StateMoveOptionStart,
            StateMoveStep,
            StateMoveDelayStart,
            StateMoveDelay,
            StateMoveAfterOptions,
            StateMoveMacroStart,
            StateMoveMacroName,
            StateMoveAfterMacro
        };

        enum TargetKind : uint8_t
        {
            TargetAbsolute,
            TargetMinimum,
            TargetBetween,
            TargetMaximum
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
            char name[JURVO_AJP_MAX_NAME_LENGTH + 1];
            Angle minimum;
            Angle between;
            Angle maximum;
            Angle current;
            uint8_t pin;
            uint16_t minimumPulseUs;
            uint16_t maximumPulseUs;
            bool attached;
        };

        struct FunctionEntry
        {
            char name[JURVO_AJP_MAX_NAME_LENGTH + 1];
            int32_t defaultValue;
            FunctionCallback callback;
            void *context;
        };

        struct MacroEntry
        {
            char name[JURVO_AJP_MAX_NAME_LENGTH + 1];
            Angle step;
            uint32_t delayMs;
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
            uint8_t servoIndex;
            TargetKind targetKind;
            Angle angle;
            Angle step;
            uint32_t delayMs;
            bool instant;
            uint8_t functionIndex;
            int32_t functionValue;
            uint8_t queryAttribute;
        };

        Stream *stream_;
        ServoEntry servos_[JURVO_AJP_MAX_SERVOS];
        FunctionEntry functions_[JURVO_AJP_MAX_FUNCTIONS];
        MacroEntry macros_[JURVO_AJP_MAX_MACROS];
        Command queue_[JURVO_AJP_MAX_QUEUED_COMMANDS];
        Command activeCommand_;

        uint8_t servoCount_;
        uint8_t functionCount_;
        uint8_t macroCount_;
        uint8_t queueHead_;
        uint8_t queueTail_;
        uint8_t queueCount_;
        Angle defaultStep_;
        uint32_t defaultDelayMs_;
        int16_t lastError_;
        uint32_t parserLastByteAt_;

        ParserState parserState_;
        TargetKind parsedTargetKind_;
        Angle parsedAngle_;
        Angle parsedStep_;
        uint32_t parsedDelay_;
        bool parsedStepSpecified_;
        bool parsedDelaySpecified_;
        bool parsedAllServos_;
        uint8_t parsedServoIndex_;
        char nameBuffer_[JURVO_AJP_MAX_NAME_LENGTH + 1];
        uint8_t nameLength_;
        char tokenBuffer_[JURVO_AJP_MAX_NAME_LENGTH + 1];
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
        uint8_t activeServoOrdinal_;
        uint8_t activeServoCount_;
        uint8_t activeServoIndex_;
        bool activeServoMoving_;
        uint32_t activeNextStepAt_;

        void consume(char value);
        void resetParser();
        void resetMovementParse();
        void reject(int16_t error, char current);
        void emitError(int16_t error);
        void reportConfigurationError(int16_t error);
        bool enqueue(const Command &command);
        void enqueueParsedFunction(bool useDefault);
        void finishMovementCommand();
        void finishQuery(uint8_t attribute);
        void finishServoListQuery();
        void finishFunctionListQuery();
        void serviceQueue(uint32_t now);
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
        bool finishStepNumber(Angle &result) const;
        bool finishDelayNumber(uint32_t &result) const;
        void resetFunctionNumber();
        bool appendFunctionNumber(char value);
        bool finishFunctionNumber(int32_t &result) const;

        void startToken(char value);
        bool appendToken(char value);
        void startName(char value);
        bool appendName(char value);
        void processMovementSuffix(char value);
        void finishFunctionNameAndReprocess(char value);
    };

}

#endif
