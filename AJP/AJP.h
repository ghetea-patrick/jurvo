#ifndef AJP_H
#define AJP_H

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
#define JURVO_AJP_MAX_SERVOS 12
#endif

#ifndef JURVO_AJP_MAX_FUNCTIONS
#define JURVO_AJP_MAX_FUNCTIONS 8
#endif

#ifndef JURVO_AJP_MAX_NAME_LENGTH
#define JURVO_AJP_MAX_NAME_LENGTH 8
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

#if JURVO_AJP_MAX_NAME_LENGTH < 2 || JURVO_AJP_MAX_NAME_LENGTH > 32
#error JURVO_AJP_MAX_NAME_LENGTH_must_be_between_2_and_32
#endif

namespace Jurvo {

class AJP {
public:
    typedef uint32_t Angle;
    typedef bool (*FunctionCallback)(int32_t value, void* context);

    static const uint32_t DefaultBaudRate = JURVO_AJP_DEFAULT_BAUD_RATE;
    static const Angle AngleScale = 100UL;
    static const uint8_t MaxServos = JURVO_AJP_MAX_SERVOS;
    static const uint8_t MaxFunctions = JURVO_AJP_MAX_FUNCTIONS;
    static const uint8_t MaxNameLength = JURVO_AJP_MAX_NAME_LENGTH;

    enum ErrorCode : int16_t {
        ErrorSyntax = -101,
        ErrorEmptyCommand = -102,
        ErrorUnknownServo = -103,
        ErrorUnknownFunction = -104,
        ErrorInvalidName = -105,
        ErrorNameTooLong = -106,
        ErrorInvalidNumber = -107,
        ErrorNumberOverflow = -108,
        ErrorAngleOutOfRange = -109,
        ErrorInvalidStep = -110,
        ErrorInvalidDelay = -111,
        ErrorFunctionInput = -112,
        ErrorFunctionRejected = -113,
        ErrorRegistryFull = -114,
        ErrorDuplicateName = -115,
        ErrorInvalidConfiguration = -116,
        ErrorServoAttach = -117
    };

    AJP();
    AJP(Angle defaultStep, uint32_t defaultDelayMs);
    AJP(const AJP&) = delete;
    AJP& operator=(const AJP&) = delete;

    template <typename SerialPort>
    void beginSerial(SerialPort& serialPort, uint32_t baudRate = DefaultBaudRate) {
        serialPort.begin(baudRate);
        begin(static_cast<Stream&>(serialPort));
    }

    void begin(Stream& stream);
    void update();

    bool addServo(const char* name, uint8_t pin, Angle minimum, Angle maximum, Angle home, uint16_t minimumPulseUs = 544, uint16_t maximumPulseUs = 2400);
    bool addFunction(const char* name, int32_t defaultValue, FunctionCallback callback, void* context = nullptr);

    bool setDefaultStep(Angle step);
    bool setDefaultDelay(uint32_t delayMs);

    Angle defaultStep() const;
    uint32_t defaultDelay() const;
    uint8_t servoCount() const;
    uint8_t functionCount() const;
    int16_t lastError() const;

    static Angle degrees(uint16_t wholeDegrees);

private:
    enum ParserState : uint8_t {
        StateIdle,
        StateExpectEnd,
        StateQuerySelector,
        StateQueryEnd,
        StateServoMultiName,
        StateServoAfterName,
        StateServoTildePending,
        StateServoLimitPending,
        StateServoAngle,
        StateMotionAtStart,
        StateMotionStep,
        StateMotionAmpStart,
        StateMotionDelay,
        StateMotionDefaultDelayEnd,
        StateMotionDefaultStepAmp,
        StateFunctionStart,
        StateFunctionMultiName,
        StateFunctionAfterName,
        StateFunctionDefaultEnd,
        StateFunctionNumber,
        StateDiscard
    };

    enum MotionMode : uint8_t {
        MotionInstant,
        MotionDefaults,
        MotionCustomStep,
        MotionCustomDelay,
        MotionCustomBoth
    };

    enum TargetKind : uint8_t {
        TargetHome,
        TargetAbsolute,
        TargetMaximum,
        TargetMinimum
    };

    enum Scope : uint8_t {
        ScopeAll,
        ScopeOne
    };

    struct ServoEntry {
        Servo driver;
        char name[JURVO_AJP_MAX_NAME_LENGTH + 1];
        Angle minimum;
        Angle maximum;
        Angle home;
        Angle current;
        Angle target;
        Angle step;
        uint32_t delayMs;
        uint32_t nextStepAt;
        uint16_t minimumPulseUs;
        uint16_t maximumPulseUs;
        bool attached;
        bool moving;
    };

    struct FunctionEntry {
        char name[JURVO_AJP_MAX_NAME_LENGTH + 1];
        int32_t defaultValue;
        FunctionCallback callback;
        void* context;
        bool registered;
    };

    struct NumberAccumulator {
        uint32_t whole;
        uint8_t wholeDigits;
        uint8_t fractionDigits;
        uint8_t fraction;
        bool decimalPoint;
    };

    Stream* stream_;
    ServoEntry servos_[JURVO_AJP_MAX_SERVOS];
    FunctionEntry functions_[JURVO_AJP_MAX_FUNCTIONS];
    uint8_t servoCount_;
    uint8_t functionCount_;
    Angle defaultStep_;
    uint32_t defaultDelayMs_;
    int16_t lastError_;

    ParserState parserState_;
    Scope scope_;
    MotionMode motionMode_;
    TargetKind targetKind_;
    NumberAccumulator number_;
    char nameBuffer_[JURVO_AJP_MAX_NAME_LENGTH + 1];
    uint8_t nameLength_;
    int32_t functionValue_;
    uint32_t functionMagnitude_;
    uint8_t functionDigits_;
    bool functionNegative_;
    bool functionSignSeen_;
    Angle parsedAngle_;
    Angle parsedStep_;
    uint32_t parsedDelay_;
    uint8_t querySelector_;
    int16_t numberError_;

    void consume(char value);
    void resetParser();
    void reject(int16_t error, char current);
    void emitError(int16_t error);
    void finishCommand();
    void finishQuery(uint8_t selector);
    void finishServoQuery(uint8_t selector);
    void executeMotion();
    void executeFunction(bool useDefault);
    void startMotion(uint8_t servoIndex, Angle target, MotionMode mode, Angle step, uint32_t delayMs, uint32_t now);
    void updateMotions(uint32_t now);
    void writeServoAngle(uint8_t servoIndex, Angle angle);
    void printAngle(Angle angle);
    void printUnsigned(uint32_t value);

    int16_t findServo(const char* name) const;
    int16_t findFunction(const char* name) const;
    bool copyAndValidateName(const char* source, char* destination, bool functionName);
    void clearNumber();
    int16_t appendNumberDigit(char value, bool allowDecimal);
    int16_t appendNumberPoint();
    bool finishAngleNumber(Angle& result) const;
    bool finishStepNumber(Angle& result) const;
    bool finishDelayNumber(uint32_t& result) const;
    void beginMotion(Scope scope, TargetKind targetKind, MotionMode mode);
    void processServoSuffix(char value);
    void finishServoNameAndReprocess(char value);
    void finishFunctionNameAndReprocess(char value);
    void resetFunctionNumber();
    bool appendFunctionNumber(char value);
    bool finishFunctionNumber(int32_t& result) const;
    void reportConfigurationError(int16_t error);
};

}

#endif
