#include "AJP.h"
#include <limits.h>
#include <string.h>

namespace Jurvo
{

    const uint8_t AJP::VersionMajor;
    const uint8_t AJP::VersionMinor;
    const uint8_t AJP::VersionPatch;
    const uint32_t AJP::DefaultBaudRate;
    const AJP::Angle AJP::AngleScale;
    const uint8_t AJP::MaxServos;
    const uint8_t AJP::MaxFunctions;
    const uint8_t AJP::MaxMacros;
    const uint8_t AJP::MaxNameLength;
    const uint8_t AJP::MaxQueuedCommands;

    AJP::AJP()
        : stream_(nullptr),
          servoCount_(0),
          functionCount_(0),
          macroCount_(0),
          queueHead_(0),
          queueTail_(0),
          queueCount_(0),
          defaultStep_(JURVO_AJP_DEFAULT_STEP_CENTIDEGREES),
          defaultDelayMs_(JURVO_AJP_DEFAULT_DELAY_MS),
          lastError_(0),
          parserLastByteAt_(0),
          parserState_(StateIdle),
          parsedTargetKind_(TargetAbsolute),
          parsedAngle_(0),
          parsedStep_(0),
          parsedDelay_(0),
          parsedStepSpecified_(false),
          parsedDelaySpecified_(false),
          parsedAllServos_(false),
          parsedServoIndex_(0),
          nameLength_(0),
          tokenLength_(0),
          functionMagnitude_(0),
          functionDigits_(0),
          functionNegative_(false),
          functionSignSeen_(false),
          parsedFunctionValue_(0),
          queryTargetKind_(0),
          queryAttribute_(0),
          activeCommandValid_(false),
          activeServoOrdinal_(0),
          activeServoCount_(0),
          activeServoIndex_(0),
          activeServoMoving_(false),
          activeNextStepAt_(0)
    {
        for (uint8_t i = 0; i < JURVO_AJP_MAX_SERVOS; ++i)
        {
            servos_[i].name[0] = '\0';
            servos_[i].minimum = 0;
            servos_[i].between = 0;
            servos_[i].maximum = 0;
            servos_[i].current = 0;
            servos_[i].pin = 0;
            servos_[i].minimumPulseUs = 0;
            servos_[i].maximumPulseUs = 0;
            servos_[i].attached = false;
        }

        for (uint8_t i = 0; i < JURVO_AJP_MAX_FUNCTIONS; ++i)
        {
            functions_[i].name[0] = '\0';
            functions_[i].defaultValue = 0;
            functions_[i].callback = nullptr;
            functions_[i].context = nullptr;
        }

        for (uint8_t i = 0; i < JURVO_AJP_MAX_MACROS; ++i)
        {
            macros_[i].name[0] = '\0';
            macros_[i].step = 0;
            macros_[i].delayMs = 0;
        }

        resetParser();
    }

    void AJP::setup(uint32_t baudRate)
    {
        if (baudRate == 0)
        {
            reportConfigurationError(ErrorInvalidConfiguration);
            return;
        }
        Serial.begin(baudRate);
        begin(static_cast<Stream &>(Serial));
    }

    void AJP::begin(Stream &serialPort)
    {
        stream_ = &serialPort;
        resetParser();
        lastError_ = 0;
    }

    void AJP::runtime()
    {
        const uint32_t now = millis();
#if JURVO_AJP_COMMAND_TIMEOUT_MS > 0
        if (parserState_ != StateIdle && static_cast<uint32_t>(now - parserLastByteAt_) > JURVO_AJP_COMMAND_TIMEOUT_MS)
        {
            if (parserState_ != StateDiscard)
            {
                emitError(ErrorCommandTimeout);
            }
            resetParser();
        }
#endif
        serviceQueue(now);

        if (stream_ != nullptr)
        {
            uint8_t processed = 0;
            while (stream_->available() > 0 && processed < JURVO_AJP_MAX_INPUT_PER_RUNTIME)
            {
                const int incoming = stream_->read();
                if (incoming < 0)
                {
                    break;
                }
                consume(static_cast<char>(incoming));
                ++processed;
            }
        }

        serviceQueue(millis());
    }

    bool AJP::newServo(const char *name, uint8_t pin, Angle minimum, Angle between, Angle maximum, uint16_t minimumPulseUs, uint16_t maximumPulseUs)
    {
        char validatedName[JURVO_AJP_MAX_NAME_LENGTH + 1];

        if (!validateIdentifier(name, validatedName, false))
        {
            if (name != nullptr && strlen(name) > JURVO_AJP_MAX_NAME_LENGTH)
            {
                reportConfigurationError(ErrorNameTooLong);
            }
            else
            {
                reportConfigurationError(ErrorInvalidIdentifier);
            }
            return false;
        }

        if (findServo(validatedName) >= 0)
        {
            reportConfigurationError(ErrorDuplicateIdentifier);
            return false;
        }

        if (servoCount_ >= JURVO_AJP_MAX_SERVOS || queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(servoCount_ >= JURVO_AJP_MAX_SERVOS ? ErrorRegistryFull : ErrorInvalidConfiguration);
            return false;
        }

        for (uint8_t i = 0; i < servoCount_; ++i)
        {
            if (servos_[i].pin == pin)
            {
                reportConfigurationError(ErrorDuplicatePin);
                return false;
            }
        }

        if (minimum >= maximum || between <= minimum || between >= maximum || maximum > 99999UL || minimum > 99999UL || minimumPulseUs == 0 || minimumPulseUs >= maximumPulseUs || maximumPulseUs > 32767U)
        {
            reportConfigurationError(ErrorInvalidConfiguration);
            return false;
        }

        ServoEntry &entry = servos_[servoCount_];
        const int channel = entry.driver.attach(pin, minimumPulseUs, maximumPulseUs);
        if (channel == 255)
        {
            reportConfigurationError(ErrorServoAttach);
            return false;
        }

        strcpy(entry.name, validatedName);
        entry.minimum = minimum;
        entry.between = between;
        entry.maximum = maximum;
        entry.current = between;
        entry.pin = pin;
        entry.minimumPulseUs = minimumPulseUs;
        entry.maximumPulseUs = maximumPulseUs;
        entry.attached = true;
        writeServoAngle(servoCount_, between);
        ++servoCount_;
        lastError_ = 0;
        return true;
    }

    bool AJP::newFunction(const char *name, int32_t defaultValue, FunctionCallback callback, void *context)
    {
        char validatedName[JURVO_AJP_MAX_NAME_LENGTH + 1];

        if (!validateIdentifier(name, validatedName, true))
        {
            if (name != nullptr && strlen(name) > JURVO_AJP_MAX_NAME_LENGTH)
            {
                reportConfigurationError(ErrorNameTooLong);
            }
            else
            {
                reportConfigurationError(ErrorInvalidIdentifier);
            }
            return false;
        }

        if (callback == nullptr)
        {
            reportConfigurationError(ErrorInvalidConfiguration);
            return false;
        }

        if (findFunction(validatedName) >= 0)
        {
            reportConfigurationError(ErrorDuplicateIdentifier);
            return false;
        }

        if (functionCount_ >= JURVO_AJP_MAX_FUNCTIONS || queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(functionCount_ >= JURVO_AJP_MAX_FUNCTIONS ? ErrorRegistryFull : ErrorInvalidConfiguration);
            return false;
        }

        FunctionEntry &entry = functions_[functionCount_];
        strcpy(entry.name, validatedName);
        entry.defaultValue = defaultValue;
        entry.callback = callback;
        entry.context = context;
        ++functionCount_;
        lastError_ = 0;
        return true;
    }

    bool AJP::newMacro(const char *name, Angle step, uint32_t delayMs)
    {
        char validatedName[JURVO_AJP_MAX_NAME_LENGTH + 1];

        if (!validateIdentifier(name, validatedName, true))
        {
            if (name != nullptr && strlen(name) > JURVO_AJP_MAX_NAME_LENGTH)
            {
                reportConfigurationError(ErrorNameTooLong);
            }
            else
            {
                reportConfigurationError(ErrorInvalidIdentifier);
            }
            return false;
        }

        if (strcmp(validatedName, "instant") == 0 || findMacro(validatedName) >= 0)
        {
            reportConfigurationError(ErrorDuplicateIdentifier);
            return false;
        }

        if (macroCount_ >= JURVO_AJP_MAX_MACROS || queueCount_ != 0 || activeCommandValid_)
        {
            reportConfigurationError(macroCount_ >= JURVO_AJP_MAX_MACROS ? ErrorRegistryFull : ErrorInvalidConfiguration);
            return false;
        }

        if (step == 0 || step > 99999UL)
        {
            reportConfigurationError(ErrorInvalidStep);
            return false;
        }

        if (delayMs > 0x7FFFFFFFUL)
        {
            reportConfigurationError(ErrorInvalidDelay);
            return false;
        }

        MacroEntry &entry = macros_[macroCount_];
        strcpy(entry.name, validatedName);
        entry.step = step;
        entry.delayMs = delayMs;
        ++macroCount_;
        lastError_ = 0;
        return true;
    }

    bool AJP::setDefaultStep(Angle step)
    {
        if (step == 0 || step > 99999UL)
        {
            reportConfigurationError(ErrorInvalidStep);
            return false;
        }
        defaultStep_ = step;
        lastError_ = 0;
        return true;
    }

    bool AJP::setDefaultDelay(uint32_t delayMs)
    {
        if (delayMs > 0x7FFFFFFFUL)
        {
            reportConfigurationError(ErrorInvalidDelay);
            return false;
        }
        defaultDelayMs_ = delayMs;
        lastError_ = 0;
        return true;
    }

    AJP::Angle AJP::defaultStep() const
    {
        return defaultStep_;
    }

    uint32_t AJP::defaultDelay() const
    {
        return defaultDelayMs_;
    }

    uint8_t AJP::servoCount() const
    {
        return servoCount_;
    }

    uint8_t AJP::functionCount() const
    {
        return functionCount_;
    }

    uint8_t AJP::macroCount() const
    {
        return macroCount_;
    }

    int16_t AJP::lastError() const
    {
        return lastError_;
    }

    AJP::Angle AJP::degree(float value)
    {
        if (!(value >= 0.0f) || value > 999.99f)
        {
            return UINT32_MAX;
        }
        const float scaled = value * 100.0f;
        const uint32_t result = static_cast<uint32_t>(scaled + 0.5f);
        return result <= 99999UL ? result : UINT32_MAX;
    }

    void AJP::consume(char value)
    {
        parserLastByteAt_ = millis();
        if (parserState_ == StateDiscard)
        {
            if (value == ';')
            {
                resetParser();
            }
            return;
        }

        if (parserState_ == StateIdle)
        {
            if (value == ' ' || value == '\t' || value == '\r' || value == '\n')
            {
                return;
            }
            if (value == ';')
            {
                emitError(ErrorEmptyCommand);
                resetParser();
                return;
            }

            if (value == '?')
            {
                parserState_ = StateQueryStart;
                return;
            }
            if (value == '\\')
            {
                nameLength_ = 0;
                nameBuffer_[0] = '\0';
                parserState_ = StateFunctionName;
                return;
            }
            if (value == '(')
            {
                resetMovementParse();
                parserState_ = StateMoveAngleStart;
                return;
            }

            reject(ErrorSyntax, value);
            return;
        }

        if (value == ' ' || value == '\t' || value == '\r' || value == '\n')
        {
            reject(ErrorSyntax, value);
            return;
        }

        switch (parserState_)
        {
        case StateQueryStart:
            if (value == '$')
            {
                queryTargetKind_ = 1;
                parserState_ = StateQueryDollarEnd;
                return;
            }
            if (value == '\\')
            {
                parserState_ = StateQueryFunctionEnd;
                return;
            }
            if (value >= 'A' && value <= 'Z')
            {
                startName(value);
                queryTargetKind_ = 0;
                parserState_ = StateQueryServoName;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateQueryServoName:
            if (value >= 'A' && value <= 'Z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == '.')
            {
                if (findServo(nameBuffer_) < 0)
                {
                    reject(ErrorUnknownServo, value);
                    return;
                }
                parserState_ = StateQueryAttributeStart;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateQueryDollarEnd:
            if (value == '.')
            {
                parserState_ = StateQueryAttributeStart;
                return;
            }
            if (value == ';')
            {
                finishServoListQuery();
                resetParser();
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateQueryFunctionEnd:
            if (value == ';')
            {
                finishFunctionListQuery();
                resetParser();
            }
            else
            {
                reject(ErrorSyntax, value);
            }
            return;

        case StateQueryAttributeStart:
            if (value >= 'a' && value <= 'z')
            {
                startToken(value);
                parserState_ = StateQueryAttribute;
                return;
            }
            reject(ErrorInvalidAttribute, value);
            return;

        case StateQueryAttribute:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendToken(value))
                {
                    reject(ErrorInvalidAttribute, value);
                }
                return;
            }
            if (value == ';')
            {
                if (strcmp(tokenBuffer_, "min") == 0)
                {
                    queryAttribute_ = 1;
                }
                else if (strcmp(tokenBuffer_, "mid") == 0)
                {
                    queryAttribute_ = 2;
                }
                else if (strcmp(tokenBuffer_, "max") == 0)
                {
                    queryAttribute_ = 3;
                }
                else if (strcmp(tokenBuffer_, "pin") == 0)
                {
                    queryAttribute_ = 4;
                }
                else
                {
                    emitError(ErrorInvalidAttribute);
                    resetParser();
                    return;
                }
                finishQuery(queryAttribute_);
                resetParser();
                return;
            }
            reject(ErrorInvalidAttribute, value);
            return;

        case StateFunctionName:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == ';' || value == '-' || (value >= '0' && value <= '9'))
            {
                finishFunctionNameAndReprocess(value);
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateFunctionNumber:
            if (value == '-' || (value >= '0' && value <= '9'))
            {
                if (!appendFunctionNumber(value))
                {
                    reject(ErrorFunctionInput, value);
                }
                return;
            }
            if (value == ';')
            {
                if (!finishFunctionNumber(parsedFunctionValue_))
                {
                    reject(ErrorFunctionInput, value);
                    return;
                }
                enqueueParsedFunction(false);
                resetParser();
                return;
            }
            reject(ErrorFunctionInput, value);
            return;

        case StateMoveAngleStart:
            if (value >= '0' && value <= '9')
            {
                clearNumber();
                const int16_t error = appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                    return;
                }
                parserState_ = StateMoveAngleNumber;
                return;
            }
            if (value >= 'a' && value <= 'z')
            {
                startToken(value);
                parserState_ = StateMoveAngleWord;
                return;
            }
            reject(ErrorInvalidNumber, value);
            return;

        case StateMoveAngleNumber:
            if ((value >= '0' && value <= '9') || value == '.')
            {
                const int16_t error = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                }
                return;
            }
            if (value == ')')
            {
                if (!finishAngleNumber(parsedAngle_))
                {
                    reject(ErrorInvalidNumber, value);
                    return;
                }
                parsedTargetKind_ = TargetAbsolute;
                parserState_ = StateMoveServoStart;
                return;
            }
            reject(ErrorInvalidNumber, value);
            return;

        case StateMoveAngleWord:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendToken(value))
                {
                    reject(ErrorSyntax, value);
                }
                return;
            }
            if (value == ')')
            {
                if (strcmp(tokenBuffer_, "min") == 0)
                {
                    parsedTargetKind_ = TargetMinimum;
                }
                else if (strcmp(tokenBuffer_, "mid") == 0)
                {
                    parsedTargetKind_ = TargetBetween;
                }
                else if (strcmp(tokenBuffer_, "max") == 0)
                {
                    parsedTargetKind_ = TargetMaximum;
                }
                else
                {
                    reject(ErrorSyntax, value);
                    return;
                }
                tokenLength_ = 0;
                tokenBuffer_[0] = '\0';
                parserState_ = StateMoveServoStart;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateMoveServoStart:
            if (value == '$')
            {
                parsedAllServos_ = true;
                parserState_ = StateMoveAfterOptions;
                return;
            }
            if (value >= 'A' && value <= 'Z')
            {
                startName(value);
                parserState_ = StateMoveServoName;
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateMoveServoName:
            if (value >= 'A' && value <= 'Z')
            {
                if (!appendName(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            parsedServoIndex_ = 0;
            {
                const int16_t index = findServo(nameBuffer_);
                if (index < 0)
                {
                    reject(ErrorUnknownServo, value);
                    return;
                }
                parsedServoIndex_ = static_cast<uint8_t>(index);
            }
            processMovementSuffix(value);
            return;

        case StateMoveAfterOptions:
            if (value == '(')
            {
                parsedStepSpecified_ = false;
                parsedDelaySpecified_ = false;
                parsedStep_ = 0;
                parsedDelay_ = 0;
                clearNumber();
                parserState_ = StateMoveOptionStart;
                return;
            }
            if (value == '<')
            {
                tokenLength_ = 0;
                tokenBuffer_[0] = '\0';
                parserState_ = StateMoveMacroStart;
                return;
            }
            if (value == ';')
            {
                finishMovementCommand();
                resetParser();
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateMoveOptionStart:
            if (value == '|')
            {
                clearNumber();
                parserState_ = StateMoveDelayStart;
                return;
            }
            if (value >= '0' && value <= '9')
            {
                clearNumber();
                {
                    const int16_t error = appendNumberDigit(value, true);
                    if (error != 0)
                    {
                        reject(error, value);
                        return;
                    }
                }
                parserState_ = StateMoveStep;
                return;
            }
            reject(ErrorInvalidStep, value);
            return;

        case StateMoveStep:
            if ((value >= '0' && value <= '9') || value == '.')
            {
                const int16_t error = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (error != 0)
                {
                    reject(error, value);
                }
                return;
            }
            if (value == '|')
            {
                if (!finishStepNumber(parsedStep_))
                {
                    reject(ErrorInvalidStep, value);
                    return;
                }
                parsedStepSpecified_ = true;
                clearNumber();
                parserState_ = StateMoveDelayStart;
                return;
            }
            reject(ErrorInvalidStep, value);
            return;

        case StateMoveDelayStart:
            if (value >= '0' && value <= '9')
            {
                clearNumber();
                const int16_t error = appendNumberDigit(value, false);
                if (error != 0)
                {
                    reject(ErrorInvalidDelay, value);
                    return;
                }
                parserState_ = StateMoveDelay;
                return;
            }
            if (value == ')')
            {
                parserState_ = StateMoveAfterOptions;
                return;
            }
            reject(ErrorInvalidDelay, value);
            return;

        case StateMoveDelay:
            if (value >= '0' && value <= '9')
            {
                const int16_t error = appendNumberDigit(value, false);
                if (error != 0)
                {
                    reject(ErrorInvalidDelay, value);
                }
                return;
            }
            if (value == ')')
            {
                if (!finishDelayNumber(parsedDelay_))
                {
                    reject(ErrorInvalidDelay, value);
                    return;
                }
                parsedDelaySpecified_ = true;
                parserState_ = StateMoveAfterOptions;
                return;
            }
            reject(ErrorInvalidDelay, value);
            return;

        case StateMoveMacroStart:
            if (value >= 'a' && value <= 'z')
            {
                startToken(value);
                parserState_ = StateMoveMacroName;
                return;
            }
            reject(ErrorInvalidIdentifier, value);
            return;

        case StateMoveMacroName:
            if (value >= 'a' && value <= 'z')
            {
                if (!appendToken(value))
                {
                    reject(ErrorNameTooLong, value);
                }
                return;
            }
            if (value == '>')
            {
                parserState_ = StateMoveAfterMacro;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateMoveAfterMacro:
            if (value == ';')
            {
                finishMovementCommand();
                resetParser();
            }
            else
            {
                reject(ErrorSyntax, value);
            }
            return;

        case StateIdle:
        case StateDiscard:
        default:
            reject(ErrorSyntax, value);
            return;
        }
    }

    void AJP::resetParser()
    {
        parserState_ = StateIdle;
        nameLength_ = 0;
        nameBuffer_[0] = '\0';
        tokenLength_ = 0;
        tokenBuffer_[0] = '\0';
        parsedFunctionValue_ = 0;
        resetFunctionNumber();
        resetMovementParse();
        queryTargetKind_ = 0;
        queryAttribute_ = 0;
        clearNumber();
    }

    void AJP::resetMovementParse()
    {
        parsedTargetKind_ = TargetAbsolute;
        parsedAngle_ = 0;
        parsedStep_ = 0;
        parsedDelay_ = 0;
        parsedStepSpecified_ = false;
        parsedDelaySpecified_ = false;
        parsedAllServos_ = false;
        parsedServoIndex_ = 0;
    }

    void AJP::reject(int16_t error, char current)
    {
        emitError(error);
        parserState_ = StateDiscard;
        if (current == ';')
        {
            resetParser();
        }
    }

    void AJP::emitError(int16_t error)
    {
        lastError_ = error;
        if (stream_ != nullptr)
        {
            stream_->println(static_cast<int>(error));
        }
    }

    void AJP::reportConfigurationError(int16_t error)
    {
        lastError_ = error;
    }

    bool AJP::enqueue(const Command &command)
    {
        if (queueCount_ >= JURVO_AJP_MAX_QUEUED_COMMANDS)
        {
            emitError(ErrorQueueFull);
            return false;
        }
        queue_[queueTail_] = command;
        queueTail_ = static_cast<uint8_t>((queueTail_ + 1U) % JURVO_AJP_MAX_QUEUED_COMMANDS);
        ++queueCount_;
        lastError_ = 0;
        return true;
    }

    void AJP::enqueueParsedFunction(bool useDefault)
    {
        const int16_t index = findFunction(nameBuffer_);
        if (index < 0)
        {
            emitError(ErrorUnknownFunction);
            return;
        }

        Command command;
        command.type = JobFunction;
        command.allServos = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.step = 0;
        command.delayMs = 0;
        command.instant = false;
        command.functionIndex = static_cast<uint8_t>(index);
        command.functionValue = useDefault ? functions_[static_cast<uint8_t>(index)].defaultValue : parsedFunctionValue_;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void AJP::finishMovementCommand()
    {
        if (servoCount_ == 0)
        {
            emitError(ErrorNoServos);
            return;
        }

        Angle step = defaultStep_;
        uint32_t delayMs = defaultDelayMs_;
        bool instant = false;

        if (tokenLength_ > 0)
        {
            if (strcmp(tokenBuffer_, "instant") == 0)
            {
                instant = true;
            }
            else
            {
                const int16_t macroIndex = findMacro(tokenBuffer_);
                if (macroIndex < 0)
                {
                    emitError(ErrorUnknownMacro);
                    return;
                }
                step = macros_[static_cast<uint8_t>(macroIndex)].step;
                delayMs = macros_[static_cast<uint8_t>(macroIndex)].delayMs;
            }
        }

        if (instant && (parsedStepSpecified_ || parsedDelaySpecified_))
        {
            emitError(ErrorMacroConflict);
            return;
        }

        if (parsedStepSpecified_)
        {
            step = parsedStep_;
        }
        if (parsedDelaySpecified_)
        {
            delayMs = parsedDelay_;
        }

        if (!instant && (step == 0 || step > 99999UL))
        {
            emitError(ErrorInvalidStep);
            return;
        }
        if (delayMs > 0x7FFFFFFFUL)
        {
            emitError(ErrorInvalidDelay);
            return;
        }

        if (parsedAllServos_)
        {
            for (uint8_t i = 0; i < servoCount_; ++i)
            {
                const Angle target = targetForServo(i, parsedTargetKind_, parsedAngle_);
                if (target < servos_[i].minimum || target > servos_[i].maximum)
                {
                    emitError(ErrorAngleOutOfRange);
                    return;
                }
            }
        }
        else
        {
            if (parsedServoIndex_ >= servoCount_)
            {
                emitError(ErrorUnknownServo);
                return;
            }
            const Angle target = targetForServo(parsedServoIndex_, parsedTargetKind_, parsedAngle_);
            if (target < servos_[parsedServoIndex_].minimum || target > servos_[parsedServoIndex_].maximum)
            {
                emitError(ErrorAngleOutOfRange);
                return;
            }
        }

        Command command;
        command.type = JobMotion;
        command.allServos = parsedAllServos_;
        command.servoIndex = parsedServoIndex_;
        command.targetKind = parsedTargetKind_;
        command.angle = parsedAngle_;
        command.step = step;
        command.delayMs = delayMs;
        command.instant = instant;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void AJP::finishQuery(uint8_t attribute)
    {
        Command command;
        command.type = JobServoAttribute;
        command.allServos = queryTargetKind_ == 1;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.step = 0;
        command.delayMs = 0;
        command.instant = false;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = attribute;

        if (!command.allServos)
        {
            const int16_t index = findServo(nameBuffer_);
            if (index < 0)
            {
                emitError(ErrorUnknownServo);
                return;
            }
            command.servoIndex = static_cast<uint8_t>(index);
        }

        enqueue(command);
    }

    void AJP::finishServoListQuery()
    {
        Command command;
        command.type = JobServoList;
        command.allServos = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.step = 0;
        command.delayMs = 0;
        command.instant = false;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void AJP::finishFunctionListQuery()
    {
        Command command;
        command.type = JobFunctionList;
        command.allServos = false;
        command.servoIndex = 0;
        command.targetKind = TargetAbsolute;
        command.angle = 0;
        command.step = 0;
        command.delayMs = 0;
        command.instant = false;
        command.functionIndex = 0;
        command.functionValue = 0;
        command.queryAttribute = 0;
        enqueue(command);
    }

    void AJP::serviceQueue(uint32_t now)
    {
        uint16_t completedJobs = 0;
        const uint16_t completionLimit = static_cast<uint16_t>(JURVO_AJP_MAX_QUEUED_COMMANDS) + 1U;

        while (completedJobs < completionLimit)
        {
            if (!activeCommandValid_)
            {
                if (queueCount_ == 0)
                {
                    return;
                }
                activeCommand_ = queue_[queueHead_];
                queueHead_ = static_cast<uint8_t>((queueHead_ + 1U) % JURVO_AJP_MAX_QUEUED_COMMANDS);
                --queueCount_;
                activeCommandValid_ = true;
                activeServoOrdinal_ = 0;
                activeServoMoving_ = false;
                activeServoCount_ = activeCommand_.allServos ? servoCount_ : 1;
            }

            if (activeCommand_.type == JobFunction)
            {
                FunctionEntry &function = functions_[activeCommand_.functionIndex];
                if (!function.callback(activeCommand_.functionValue, function.context))
                {
                    emitError(ErrorFunctionRejected);
                }
                else
                {
                    lastError_ = 0;
                }
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.type == JobServoList)
            {
                if (stream_ != nullptr)
                {
                    for (uint8_t i = 0; i < servoCount_; ++i)
                    {
                        if (i != 0)
                        {
                            stream_->print(' ');
                        }
                        stream_->print(servos_[i].name);
                    }
                    stream_->println();
                }
                lastError_ = 0;
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.type == JobFunctionList)
            {
                if (stream_ != nullptr)
                {
                    for (uint8_t i = 0; i < functionCount_; ++i)
                    {
                        if (i != 0)
                        {
                            stream_->print(' ');
                        }
                        stream_->print(functions_[i].name);
                    }
                    stream_->println();
                }
                lastError_ = 0;
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeCommand_.type == JobServoAttribute)
            {
                if (stream_ != nullptr)
                {
                    const uint8_t beginIndex = activeCommand_.allServos ? 0 : activeCommand_.servoIndex;
                    const uint8_t endIndex = activeCommand_.allServos ? servoCount_ : static_cast<uint8_t>(activeCommand_.servoIndex + 1U);
                    for (uint8_t i = beginIndex; i < endIndex; ++i)
                    {
                        if (i != beginIndex)
                        {
                            stream_->print(' ');
                        }
                        if (activeCommand_.queryAttribute == 1)
                        {
                            printAngle(servos_[i].minimum);
                        }
                        else if (activeCommand_.queryAttribute == 2)
                        {
                            printAngle(servos_[i].between);
                        }
                        else if (activeCommand_.queryAttribute == 3)
                        {
                            printAngle(servos_[i].maximum);
                        }
                        else
                        {
                            printUnsigned(servos_[i].pin);
                        }
                    }
                    stream_->println();
                }
                lastError_ = 0;
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            if (activeServoMoving_)
            {
                if (static_cast<int32_t>(now - activeNextStepAt_) < 0)
                {
                    return;
                }

                ServoEntry &servo = servos_[activeServoIndex_];
                const Angle distance = servo.current < targetForServo(activeServoIndex_, activeCommand_.targetKind, activeCommand_.angle)
                                           ? targetForServo(activeServoIndex_, activeCommand_.targetKind, activeCommand_.angle) - servo.current
                                           : servo.current - targetForServo(activeServoIndex_, activeCommand_.targetKind, activeCommand_.angle);
                const Angle increment = distance <= activeCommand_.step ? distance : activeCommand_.step;
                const Angle target = targetForServo(activeServoIndex_, activeCommand_.targetKind, activeCommand_.angle);
                if (servo.current < target)
                {
                    servo.current += increment;
                }
                else
                {
                    servo.current -= increment;
                }
                writeServoAngle(activeServoIndex_, servo.current);

                if (servo.current == target)
                {
                    activeServoMoving_ = false;
                    ++activeServoOrdinal_;
                }
                else
                {
                    activeNextStepAt_ = now + activeCommand_.delayMs;
                    return;
                }
                continue;
            }

            if (activeServoOrdinal_ >= activeServoCount_)
            {
                activeCommandValid_ = false;
                ++completedJobs;
                continue;
            }

            activeServoIndex_ = activeCommand_.allServos ? activeServoOrdinal_ : activeCommand_.servoIndex;
            const Angle target = targetForServo(activeServoIndex_, activeCommand_.targetKind, activeCommand_.angle);
            ServoEntry &servo = servos_[activeServoIndex_];

            if (activeCommand_.instant)
            {
                servo.current = target;
                writeServoAngle(activeServoIndex_, target);
                ++activeServoOrdinal_;
                continue;
            }

            if (servo.current == target)
            {
                ++activeServoOrdinal_;
                continue;
            }

            const Angle distance = servo.current < target ? target - servo.current : servo.current - target;
            const Angle increment = distance <= activeCommand_.step ? distance : activeCommand_.step;
            if (servo.current < target)
            {
                servo.current += increment;
            }
            else
            {
                servo.current -= increment;
            }
            writeServoAngle(activeServoIndex_, servo.current);

            if (servo.current == target)
            {
                ++activeServoOrdinal_;
                continue;
            }

            activeServoMoving_ = true;
            activeNextStepAt_ = now + activeCommand_.delayMs;
            return;
        }
    }

    void AJP::writeServoAngle(uint8_t servoIndex, Angle angle)
    {
        ServoEntry &entry = servos_[servoIndex];
        if (!entry.attached || entry.maximum <= entry.minimum)
        {
            return;
        }

        const uint32_t angleOffset = angle - entry.minimum;
        const uint32_t angleRange = entry.maximum - entry.minimum;
        const uint32_t pulseRange = static_cast<uint32_t>(entry.maximumPulseUs - entry.minimumPulseUs);
        const uint32_t scaled = angleOffset * pulseRange;
        const uint32_t pulseOffset = (scaled + angleRange / 2UL) / angleRange;
        const uint32_t pulse = static_cast<uint32_t>(entry.minimumPulseUs) + pulseOffset;
        entry.driver.writeMicroseconds(static_cast<int>(pulse));
    }

    AJP::Angle AJP::targetForServo(uint8_t servoIndex, TargetKind kind, Angle absolute) const
    {
        const ServoEntry &entry = servos_[servoIndex];
        if (kind == TargetMinimum)
        {
            return entry.minimum;
        }
        if (kind == TargetBetween)
        {
            return entry.between;
        }
        if (kind == TargetMaximum)
        {
            return entry.maximum;
        }
        return absolute;
    }

    void AJP::printAngle(Angle angle)
    {
        if (stream_ == nullptr)
        {
            return;
        }
        printUnsigned(angle / 100UL);
        stream_->print('.');
        const uint8_t fraction = static_cast<uint8_t>(angle % 100UL);
        if (fraction < 10U)
        {
            stream_->print('0');
        }
        stream_->print(static_cast<unsigned int>(fraction));
    }

    void AJP::printUnsigned(uint32_t value)
    {
        if (stream_ != nullptr)
        {
            stream_->print(static_cast<unsigned long>(value));
        }
    }

    int16_t AJP::findServo(const char *name) const
    {
        if (name == nullptr)
        {
            return -1;
        }
        for (uint8_t i = 0; i < servoCount_; ++i)
        {
            if (strcmp(servos_[i].name, name) == 0)
            {
                return static_cast<int16_t>(i);
            }
        }
        return -1;
    }

    int16_t AJP::findFunction(const char *name) const
    {
        if (name == nullptr)
        {
            return -1;
        }
        for (uint8_t i = 0; i < functionCount_; ++i)
        {
            if (strcmp(functions_[i].name, name) == 0)
            {
                return static_cast<int16_t>(i);
            }
        }
        return -1;
    }

    int16_t AJP::findMacro(const char *name) const
    {
        if (name == nullptr)
        {
            return -1;
        }
        for (uint8_t i = 0; i < macroCount_; ++i)
        {
            if (strcmp(macros_[i].name, name) == 0)
            {
                return static_cast<int16_t>(i);
            }
        }
        return -1;
    }

    bool AJP::validateIdentifier(const char *source, char *destination, bool functionName) const
    {
        if (source == nullptr || destination == nullptr || source[0] == '\0')
        {
            return false;
        }

        const size_t length = strlen(source);
        if (length > JURVO_AJP_MAX_NAME_LENGTH)
        {
            return false;
        }

        for (size_t i = 0; i < length; ++i)
        {
            const char value = source[i];
            if (functionName)
            {
                if (value < 'a' || value > 'z')
                {
                    return false;
                }
            }
            else if (value < 'A' || value > 'Z')
            {
                return false;
            }
        }

        memcpy(destination, source, length + 1U);
        return true;
    }

    void AJP::clearNumber()
    {
        number_.whole = 0;
        number_.wholeDigits = 0;
        number_.fraction = 0;
        number_.fractionDigits = 0;
        number_.decimalPoint = false;
    }

    int16_t AJP::appendNumberDigit(char value, bool allowDecimal)
    {
        if (value < '0' || value > '9')
        {
            return ErrorInvalidNumber;
        }

        const uint8_t digit = static_cast<uint8_t>(value - '0');
        if (number_.decimalPoint)
        {
            if (!allowDecimal || number_.fractionDigits >= 2U)
            {
                return ErrorInvalidNumber;
            }
            number_.fraction = static_cast<uint8_t>(number_.fraction * 10U + digit);
            ++number_.fractionDigits;
            return 0;
        }

        if (number_.wholeDigits >= 10U || number_.whole > (UINT32_MAX - digit) / 10UL)
        {
            return ErrorNumberOverflow;
        }
        number_.whole = number_.whole * 10UL + digit;
        ++number_.wholeDigits;
        return 0;
    }

    int16_t AJP::appendNumberPoint()
    {
        if (number_.decimalPoint || number_.wholeDigits == 0)
        {
            return ErrorInvalidNumber;
        }
        number_.decimalPoint = true;
        return 0;
    }

    bool AJP::finishAngleNumber(Angle &result) const
    {
        if (number_.wholeDigits == 0 || (number_.decimalPoint && number_.fractionDigits == 0U))
        {
            return false;
        }
        if (number_.whole > 999UL)
        {
            return false;
        }
        uint8_t fraction = number_.fraction;
        if (number_.decimalPoint && number_.fractionDigits == 1U)
        {
            fraction = static_cast<uint8_t>(fraction * 10U);
        }
        result = number_.whole * 100UL + fraction;
        return result <= 99999UL;
    }

    bool AJP::finishStepNumber(Angle &result) const
    {
        if (!finishAngleNumber(result) || result == 0)
        {
            return false;
        }
        return true;
    }

    bool AJP::finishDelayNumber(uint32_t &result) const
    {
        if (number_.wholeDigits == 0 || number_.decimalPoint || number_.whole > 0x7FFFFFFFUL)
        {
            return false;
        }
        result = number_.whole;
        return true;
    }

    void AJP::resetFunctionNumber()
    {
        functionMagnitude_ = 0;
        functionDigits_ = 0;
        functionNegative_ = false;
        functionSignSeen_ = false;
    }

    bool AJP::appendFunctionNumber(char value)
    {
        if (value == '-')
        {
            if (functionSignSeen_ || functionDigits_ != 0U)
            {
                return false;
            }
            functionSignSeen_ = true;
            functionNegative_ = true;
            return true;
        }

        if (value < '0' || value > '9' || functionDigits_ >= 10U)
        {
            return false;
        }

        const uint8_t digit = static_cast<uint8_t>(value - '0');
        const uint32_t maximum = functionNegative_ ? 2147483648UL : 2147483647UL;
        if (functionMagnitude_ > (maximum - digit) / 10UL)
        {
            return false;
        }

        functionMagnitude_ = functionMagnitude_ * 10UL + digit;
        ++functionDigits_;
        return true;
    }

    bool AJP::finishFunctionNumber(int32_t &result) const
    {
        if (functionDigits_ == 0U)
        {
            return false;
        }
        if (functionNegative_)
        {
            if (functionMagnitude_ == 2147483648UL)
            {
                result = INT32_MIN;
            }
            else
            {
                result = -static_cast<int32_t>(functionMagnitude_);
            }
        }
        else
        {
            result = static_cast<int32_t>(functionMagnitude_);
        }
        return true;
    }

    void AJP::startToken(char value)
    {
        tokenLength_ = 1;
        tokenBuffer_[0] = value;
        tokenBuffer_[1] = '\0';
    }

    bool AJP::appendToken(char value)
    {
        if (tokenLength_ >= JURVO_AJP_MAX_NAME_LENGTH)
        {
            return false;
        }
        tokenBuffer_[tokenLength_++] = value;
        tokenBuffer_[tokenLength_] = '\0';
        return true;
    }

    void AJP::startName(char value)
    {
        nameLength_ = 1;
        nameBuffer_[0] = value;
        nameBuffer_[1] = '\0';
    }

    bool AJP::appendName(char value)
    {
        if (nameLength_ >= JURVO_AJP_MAX_NAME_LENGTH)
        {
            return false;
        }
        nameBuffer_[nameLength_++] = value;
        nameBuffer_[nameLength_] = '\0';
        return true;
    }

    void AJP::processMovementSuffix(char value)
    {
        parserState_ = StateMoveAfterOptions;
        if (value == '(')
        {
            parsedStepSpecified_ = false;
            parsedDelaySpecified_ = false;
            parsedStep_ = 0;
            parsedDelay_ = 0;
            clearNumber();
            parserState_ = StateMoveOptionStart;
            return;
        }
        if (value == '<')
        {
            tokenLength_ = 0;
            tokenBuffer_[0] = '\0';
            parserState_ = StateMoveMacroStart;
            return;
        }
        if (value == ';')
        {
            finishMovementCommand();
            resetParser();
            return;
        }
        reject(ErrorSyntax, value);
    }

    void AJP::finishFunctionNameAndReprocess(char value)
    {
        if (nameLength_ == 0)
        {
            reject(ErrorInvalidIdentifier, value);
            return;
        }

        if (findFunction(nameBuffer_) < 0)
        {
            reject(ErrorUnknownFunction, value);
            return;
        }

        if (value == ';')
        {
            enqueueParsedFunction(true);
            resetParser();
            return;
        }

        resetFunctionNumber();
        if (!appendFunctionNumber(value))
        {
            reject(ErrorFunctionInput, value);
            return;
        }
        parserState_ = StateFunctionNumber;
    }

}
