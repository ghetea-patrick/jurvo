#include "AJP.h"
#include <limits.h>
#include <string.h>

namespace Jurvo {

const uint32_t AJP::DefaultBaudRate;
const AJP::Angle AJP::AngleScale;
const uint8_t AJP::MaxServos;
const uint8_t AJP::MaxFunctions;
const uint8_t AJP::MaxNameLength;

AJP::AJP()
    : stream_(nullptr),
      servoCount_(0),
      functionCount_(0),
      defaultStep_(JURVO_AJP_DEFAULT_STEP_CENTIDEGREES),
      defaultDelayMs_(JURVO_AJP_DEFAULT_DELAY_MS),
      lastError_(0),
      parserState_(StateIdle),
      scope_(ScopeAll),
      motionMode_(MotionDefaults),
      targetKind_(TargetHome),
      nameLength_(0),
      functionValue_(0),
      functionMagnitude_(0),
      functionDigits_(0),
      functionNegative_(false),
      functionSignSeen_(false),
      parsedAngle_(0),
      parsedStep_(0),
      parsedDelay_(0),
      querySelector_(0),
      numberError_(0) {
    for (uint8_t i = 0; i < JURVO_AJP_MAX_SERVOS; ++i) {
        servos_[i].name[0] = '\0';
        servos_[i].minimum = 0;
        servos_[i].maximum = 0;
        servos_[i].home = 0;
        servos_[i].current = 0;
        servos_[i].target = 0;
        servos_[i].step = 0;
        servos_[i].delayMs = 0;
        servos_[i].nextStepAt = 0;
        servos_[i].minimumPulseUs = 0;
        servos_[i].maximumPulseUs = 0;
        servos_[i].attached = false;
        servos_[i].moving = false;
    }
    for (uint8_t i = 0; i < JURVO_AJP_MAX_FUNCTIONS; ++i) {
        functions_[i].name[0] = '\0';
        functions_[i].defaultValue = 0;
        functions_[i].callback = nullptr;
        functions_[i].context = nullptr;
        functions_[i].registered = false;
    }
    resetParser();
}

AJP::AJP(Angle defaultStep, uint32_t defaultDelayMs)
    : AJP() {
    if (defaultStep == 0 || defaultStep > 99999UL) {
        lastError_ = ErrorInvalidStep;
    } else {
        defaultStep_ = defaultStep;
    }
    if (defaultDelayMs > 0x7FFFFFFFUL) {
        if (lastError_ == 0) {
            lastError_ = ErrorInvalidDelay;
        }
    } else {
        defaultDelayMs_ = defaultDelayMs;
    }
}

void AJP::begin(Stream& stream) {
    stream_ = &stream;
    resetParser();
}

void AJP::update() {
    if (stream_ == nullptr) {
        return;
    }

    updateMotions(millis());

    while (stream_->available() > 0) {
        const int incoming = stream_->read();
        if (incoming < 0) {
            break;
        }
        consume(static_cast<char>(incoming));
    }
}

bool AJP::addServo(const char* name, uint8_t pin, Angle minimum, Angle maximum, Angle home, uint16_t minimumPulseUs, uint16_t maximumPulseUs) {
    char validatedName[JURVO_AJP_MAX_NAME_LENGTH + 1];

    if (!copyAndValidateName(name, validatedName, false)) {
        return false;
    }

    if (findServo(validatedName) >= 0) {
        reportConfigurationError(ErrorDuplicateName);
        return false;
    }

    if (servoCount_ >= JURVO_AJP_MAX_SERVOS) {
        reportConfigurationError(ErrorRegistryFull);
        return false;
    }

    if (minimum >= maximum || maximum > 99999UL || home < minimum || home > maximum || minimumPulseUs == 0 || minimumPulseUs >= maximumPulseUs || maximumPulseUs > 32767U) {
        reportConfigurationError(ErrorInvalidConfiguration);
        return false;
    }

    ServoEntry& entry = servos_[servoCount_];
    const uint8_t channel = entry.driver.attach(pin, minimumPulseUs, maximumPulseUs);
    if (channel == 255U) {
        reportConfigurationError(ErrorServoAttach);
        return false;
    }

    strcpy(entry.name, validatedName);
    entry.minimum = minimum;
    entry.maximum = maximum;
    entry.home = home;
    entry.current = home;
    entry.target = home;
    entry.step = defaultStep_;
    entry.delayMs = defaultDelayMs_;
    entry.nextStepAt = 0;
    entry.minimumPulseUs = minimumPulseUs;
    entry.maximumPulseUs = maximumPulseUs;
    entry.attached = true;
    entry.moving = false;

    writeServoAngle(servoCount_, home);
    ++servoCount_;
    lastError_ = 0;
    return true;
}

bool AJP::addFunction(const char* name, int32_t defaultValue, FunctionCallback callback, void* context) {
    char validatedName[JURVO_AJP_MAX_NAME_LENGTH + 1];

    if (!copyAndValidateName(name, validatedName, true)) {
        return false;
    }

    if (callback == nullptr) {
        reportConfigurationError(ErrorInvalidConfiguration);
        return false;
    }

    if (findFunction(validatedName) >= 0) {
        reportConfigurationError(ErrorDuplicateName);
        return false;
    }

    if (functionCount_ >= JURVO_AJP_MAX_FUNCTIONS) {
        reportConfigurationError(ErrorRegistryFull);
        return false;
    }

    FunctionEntry& entry = functions_[functionCount_];
    strcpy(entry.name, validatedName);
    entry.defaultValue = defaultValue;
    entry.callback = callback;
    entry.context = context;
    entry.registered = true;
    ++functionCount_;
    lastError_ = 0;
    return true;
}

bool AJP::setDefaultStep(Angle step) {
    if (step == 0 || step > 99999UL) {
        reportConfigurationError(ErrorInvalidStep);
        return false;
    }
    defaultStep_ = step;
    lastError_ = 0;
    return true;
}

bool AJP::setDefaultDelay(uint32_t delayMs) {
    if (delayMs > 0x7FFFFFFFUL) {
        reportConfigurationError(ErrorInvalidDelay);
        return false;
    }
    defaultDelayMs_ = delayMs;
    lastError_ = 0;
    return true;
}

AJP::Angle AJP::defaultStep() const {
    return defaultStep_;
}

uint32_t AJP::defaultDelay() const {
    return defaultDelayMs_;
}

uint8_t AJP::servoCount() const {
    return servoCount_;
}

uint8_t AJP::functionCount() const {
    return functionCount_;
}

int16_t AJP::lastError() const {
    return lastError_;
}

AJP::Angle AJP::degrees(uint16_t wholeDegrees) {
    return static_cast<Angle>(wholeDegrees) * AngleScale;
}

void AJP::consume(char value) {
    if (parserState_ == StateDiscard) {
        if (value == ';') {
            resetParser();
        }
        return;
    }

    if (parserState_ == StateIdle) {
        if (value == ' ' || value == '\t' || value == '\r' || value == '\n') {
            return;
        }
        if (value == ';') {
            emitError(ErrorEmptyCommand);
            resetParser();
            return;
        }

        nameLength_ = 0;
        nameBuffer_[0] = '\0';
        parsedAngle_ = 0;
        parsedStep_ = 0;
        parsedDelay_ = 0;

        if (value == '!') {
            beginMotion(ScopeAll, TargetHome, MotionInstant);
            parserState_ = StateExpectEnd;
            return;
        }
        if (value == '#') {
            beginMotion(ScopeAll, TargetHome, MotionDefaults);
            parserState_ = StateExpectEnd;
            return;
        }
        if (value == '@') {
            beginMotion(ScopeAll, TargetHome, MotionCustomStep);
            parserState_ = StateMotionAtStart;
            return;
        }
        if (value == '&') {
            beginMotion(ScopeAll, TargetHome, MotionCustomDelay);
            clearNumber();
            parserState_ = StateMotionDelay;
            return;
        }
        if (value == '?') {
            parserState_ = StateQuerySelector;
            return;
        }
        if (value == ':') {
            parserState_ = StateServoMultiName;
            return;
        }
        if (value == '\\') {
            parserState_ = StateFunctionStart;
            return;
        }
        if (value >= 'A' && value <= 'Z') {
            nameBuffer_[0] = value;
            nameBuffer_[1] = '\0';
            nameLength_ = 1;
            parserState_ = StateServoAfterName;
            return;
        }

        reject(ErrorSyntax, value);
        return;
    }

    if (value == ' ' || value == '\t' || value == '\r' || value == '\n') {
        reject(ErrorSyntax, value);
        return;
    }

    switch (parserState_) {
        case StateExpectEnd:
            if (value == ';') {
                finishCommand();
                resetParser();
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateQuerySelector:
            if (value == '^' || value == '_' || value == '#' || value == '@' || value == '&' || value == '=') {
                querySelector_ = static_cast<uint8_t>(value);
                parserState_ = StateQueryEnd;
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateQueryEnd:
            if (value == ';') {
                finishQuery(querySelector_);
                resetParser();
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateServoMultiName:
            if (value >= 'A' && value <= 'Z') {
                if (nameLength_ >= JURVO_AJP_MAX_NAME_LENGTH) {
                    reject(ErrorNameTooLong, value);
                    return;
                }
                nameBuffer_[nameLength_++] = value;
                nameBuffer_[nameLength_] = '\0';
                return;
            }
            if (nameLength_ < 2) {
                reject(ErrorInvalidName, value);
                return;
            }
            finishServoNameAndReprocess(value);
            return;

        case StateServoAfterName:
            if (value == ';') {
                reject(ErrorSyntax, value);
                return;
            }
            if (value == '!') {
                beginMotion(ScopeOne, TargetHome, MotionInstant);
                parserState_ = StateExpectEnd;
                return;
            }
            if (value == '#') {
                beginMotion(ScopeOne, TargetHome, MotionDefaults);
                parserState_ = StateExpectEnd;
                return;
            }
            if (value == '~') {
                parserState_ = StateServoTildePending;
                return;
            }
            if (value == '^' || value == '_') {
                beginMotion(ScopeOne, value == '^' ? TargetMaximum : TargetMinimum, MotionDefaults);
                parserState_ = StateServoLimitPending;
                return;
            }
            if (value == '@') {
                beginMotion(ScopeOne, TargetHome, MotionCustomStep);
                parserState_ = StateMotionAtStart;
                return;
            }
            if (value == '&') {
                beginMotion(ScopeOne, TargetHome, MotionCustomDelay);
                clearNumber();
                parserState_ = StateMotionDelay;
                return;
            }
            if (value >= '0' && value <= '9') {
                beginMotion(ScopeOne, TargetAbsolute, MotionDefaults);
                clearNumber();
                numberError_ = appendNumberDigit(value, true);
                if (numberError_ != 0) {
                    reject(numberError_, value);
                    return;
                }
                parserState_ = StateServoAngle;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateServoTildePending:
            if (value == ';') {
                finishServoQuery('~');
                resetParser();
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateServoLimitPending:
            if (value == ';') {
                finishServoQuery(targetKind_ == TargetMaximum ? '^' : '_');
                resetParser();
                return;
            }
            processServoSuffix(value);
            return;

        case StateServoAngle:
            if ((value >= '0' && value <= '9') || value == '.') {
                numberError_ = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (numberError_ != 0) {
                    reject(numberError_, value);
                }
                return;
            }
            if (!finishAngleNumber(parsedAngle_)) {
                reject(ErrorInvalidNumber, value);
                return;
            }
            processServoSuffix(value);
            return;

        case StateMotionAtStart:
            if (value == '#') {
                motionMode_ = MotionDefaults;
                parserState_ = StateMotionDefaultStepAmp;
                return;
            }
            if ((value >= '0' && value <= '9') || value == '.') {
                clearNumber();
                numberError_ = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (numberError_ != 0) {
                    reject(numberError_, value);
                    return;
                }
                motionMode_ = MotionCustomStep;
                parserState_ = StateMotionStep;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateMotionStep:
            if ((value >= '0' && value <= '9') || value == '.') {
                numberError_ = value == '.' ? appendNumberPoint() : appendNumberDigit(value, true);
                if (numberError_ != 0) {
                    reject(numberError_, value);
                }
                return;
            }
            if (value == '&') {
                if (!finishStepNumber(parsedStep_)) {
                    reject(ErrorInvalidStep, value);
                    return;
                }
                parserState_ = StateMotionAmpStart;
                return;
            }
            if (value == ';') {
                if (!finishStepNumber(parsedStep_)) {
                    reject(ErrorInvalidStep, value);
                    return;
                }
                motionMode_ = MotionCustomStep;
                executeMotion();
                resetParser();
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateMotionAmpStart:
            if (value == '#') {
                motionMode_ = MotionCustomStep;
                parserState_ = StateMotionDefaultDelayEnd;
                return;
            }
            if (value >= '0' && value <= '9') {
                clearNumber();
                numberError_ = appendNumberDigit(value, false);
                if (numberError_ != 0) {
                    reject(numberError_, value);
                    return;
                }
                motionMode_ = MotionCustomBoth;
                parserState_ = StateMotionDelay;
                return;
            }
            reject(ErrorInvalidDelay, value);
            return;

        case StateMotionDefaultStepAmp:
            if (value == '&') {
                motionMode_ = MotionCustomDelay;
                clearNumber();
                parserState_ = StateMotionDelay;
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateMotionDelay:
            if (value >= '0' && value <= '9') {
                numberError_ = appendNumberDigit(value, false);
                if (numberError_ != 0) {
                    reject(numberError_, value);
                }
                return;
            }
            if (value == ';') {
                if (!finishDelayNumber(parsedDelay_)) {
                    reject(ErrorInvalidDelay, value);
                    return;
                }
                executeMotion();
                resetParser();
                return;
            }
            reject(ErrorInvalidDelay, value);
            return;

        case StateMotionDefaultDelayEnd:
            if (value == ';') {
                executeMotion();
                resetParser();
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateFunctionStart:
            if (value == ':') {
                parserState_ = StateFunctionMultiName;
                return;
            }
            if ((value >= 'a' && value <= 'z') || (value >= 'A' && value <= 'Z')) {
                nameBuffer_[0] = value;
                nameBuffer_[1] = '\0';
                nameLength_ = 1;
                parserState_ = StateFunctionAfterName;
                return;
            }
            reject(ErrorInvalidName, value);
            return;

        case StateFunctionMultiName:
            if ((value >= 'a' && value <= 'z') || (value >= 'A' && value <= 'Z')) {
                if (nameLength_ >= JURVO_AJP_MAX_NAME_LENGTH) {
                    reject(ErrorNameTooLong, value);
                    return;
                }
                nameBuffer_[nameLength_++] = value;
                nameBuffer_[nameLength_] = '\0';
                return;
            }
            if (nameLength_ < 2) {
                reject(ErrorInvalidName, value);
                return;
            }
            finishFunctionNameAndReprocess(value);
            return;

        case StateFunctionAfterName:
            if (value == ';') {
                executeFunction(true);
                resetParser();
                return;
            }
            if (value == '#') {
                parserState_ = StateFunctionDefaultEnd;
                return;
            }
            if (value == '-' || (value >= '0' && value <= '9')) {
                resetFunctionNumber();
                if (!appendFunctionNumber(value)) {
                    reject(ErrorFunctionInput, value);
                    return;
                }
                parserState_ = StateFunctionNumber;
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateFunctionDefaultEnd:
            if (value == ';') {
                executeFunction(true);
                resetParser();
            } else {
                reject(ErrorSyntax, value);
            }
            return;

        case StateFunctionNumber:
            if ((value >= '0' && value <= '9') || value == '-') {
                if (!appendFunctionNumber(value)) {
                    reject(ErrorFunctionInput, value);
                }
                return;
            }
            if (value == ';') {
                if (!finishFunctionNumber(functionValue_)) {
                    reject(ErrorFunctionInput, value);
                    return;
                }
                executeFunction(false);
                resetParser();
                return;
            }
            reject(ErrorSyntax, value);
            return;

        case StateIdle:
        case StateDiscard:
        default:
            reject(ErrorSyntax, value);
            return;
    }
}

void AJP::resetParser() {
    parserState_ = StateIdle;
    scope_ = ScopeAll;
    motionMode_ = MotionDefaults;
    targetKind_ = TargetHome;
    nameLength_ = 0;
    nameBuffer_[0] = '\0';
    functionValue_ = 0;
    functionMagnitude_ = 0;
    functionDigits_ = 0;
    functionNegative_ = false;
    functionSignSeen_ = false;
    parsedAngle_ = 0;
    parsedStep_ = 0;
    parsedDelay_ = 0;
    querySelector_ = 0;
    numberError_ = 0;
    clearNumber();
}

void AJP::reject(int16_t error, char current) {
    emitError(error);
    parserState_ = StateDiscard;
    if (current == ';') {
        resetParser();
    }
}

void AJP::emitError(int16_t error) {
    lastError_ = error;
    if (stream_ != nullptr) {
        stream_->print(static_cast<int>(error));
        stream_->println();
    }
}

void AJP::finishCommand() {
    executeMotion();
}

void AJP::finishQuery(uint8_t selector) {
    if (stream_ == nullptr) {
        return;
    }

    if (selector == '^' || selector == '_' || selector == '#') {
        for (uint8_t i = 0; i < servoCount_; ++i) {
            if (i != 0) {
                stream_->print(' ');
            }
            if (selector == '^') {
                printAngle(servos_[i].maximum);
            } else if (selector == '_') {
                printAngle(servos_[i].minimum);
            } else {
                printAngle(servos_[i].home);
            }
        }
        stream_->println();
        lastError_ = 0;
        return;
    }

    if (selector == '@') {
        printAngle(defaultStep_);
        stream_->println();
        lastError_ = 0;
        return;
    }
    if (selector == '&') {
        printUnsigned(defaultDelayMs_);
        stream_->println();
        lastError_ = 0;
        return;
    }
    if (selector == '=') {
        printUnsigned(servoCount_);
        stream_->println();
        lastError_ = 0;
        return;
    }

    emitError(ErrorSyntax);
}

void AJP::finishServoQuery(uint8_t selector) {
    const int16_t index = findServo(nameBuffer_);
    if (index < 0) {
        emitError(ErrorUnknownServo);
        return;
    }

    if (stream_ != nullptr) {
        const ServoEntry& entry = servos_[static_cast<uint8_t>(index)];
        if (selector == '^') {
            printAngle(entry.maximum);
        } else if (selector == '_') {
            printAngle(entry.minimum);
        } else if (selector == '~') {
            printAngle(entry.home);
        } else {
            emitError(ErrorSyntax);
            return;
        }
        stream_->println();
    }
    lastError_ = 0;
}

void AJP::executeMotion() {
    Angle step = defaultStep_;
    uint32_t delayMs = defaultDelayMs_;

    if (motionMode_ == MotionCustomStep || motionMode_ == MotionCustomBoth) {
        step = parsedStep_;
    }
    if (motionMode_ == MotionCustomDelay || motionMode_ == MotionCustomBoth) {
        delayMs = parsedDelay_;
    }

    if (motionMode_ != MotionInstant && step == 0) {
        emitError(ErrorInvalidStep);
        return;
    }
    if (delayMs > 0x7FFFFFFFUL) {
        emitError(ErrorInvalidDelay);
        return;
    }

    const uint32_t now = millis();

    if (scope_ == ScopeAll) {
        for (uint8_t i = 0; i < servoCount_; ++i) {
            Angle target = servos_[i].home;
            if (targetKind_ == TargetMaximum) {
                target = servos_[i].maximum;
            } else if (targetKind_ == TargetMinimum) {
                target = servos_[i].minimum;
            } else if (targetKind_ == TargetAbsolute) {
                target = parsedAngle_;
            }
            if (target < servos_[i].minimum || target > servos_[i].maximum) {
                emitError(ErrorAngleOutOfRange);
                return;
            }
        }
        for (uint8_t i = 0; i < servoCount_; ++i) {
            Angle target = servos_[i].home;
            if (targetKind_ == TargetMaximum) {
                target = servos_[i].maximum;
            } else if (targetKind_ == TargetMinimum) {
                target = servos_[i].minimum;
            } else if (targetKind_ == TargetAbsolute) {
                target = parsedAngle_;
            }
            startMotion(i, target, motionMode_, step, delayMs, now);
        }
        lastError_ = 0;
        return;
    }

    const int16_t index = findServo(nameBuffer_);
    if (index < 0) {
        emitError(ErrorUnknownServo);
        return;
    }

    ServoEntry& entry = servos_[static_cast<uint8_t>(index)];
    Angle target = entry.home;
    if (targetKind_ == TargetMaximum) {
        target = entry.maximum;
    } else if (targetKind_ == TargetMinimum) {
        target = entry.minimum;
    } else if (targetKind_ == TargetAbsolute) {
        target = parsedAngle_;
    }

    if (target < entry.minimum || target > entry.maximum) {
        emitError(ErrorAngleOutOfRange);
        return;
    }

    startMotion(static_cast<uint8_t>(index), target, motionMode_, step, delayMs, now);
    lastError_ = 0;
}

void AJP::executeFunction(bool useDefault) {
    const int16_t index = findFunction(nameBuffer_);
    if (index < 0) {
        emitError(ErrorUnknownFunction);
        return;
    }

    FunctionEntry& entry = functions_[static_cast<uint8_t>(index)];
    const int32_t value = useDefault ? entry.defaultValue : functionValue_;
    if (!entry.callback(value, entry.context)) {
        emitError(ErrorFunctionRejected);
        return;
    }
    lastError_ = 0;
}

void AJP::startMotion(uint8_t servoIndex, Angle target, MotionMode mode, Angle step, uint32_t delayMs, uint32_t now) {
    ServoEntry& entry = servos_[servoIndex];

    if (mode == MotionInstant) {
        entry.target = target;
        entry.current = target;
        entry.moving = false;
        writeServoAngle(servoIndex, target);
        return;
    }

    entry.target = target;
    entry.step = step;
    entry.delayMs = delayMs;

    if (entry.current == target) {
        entry.moving = false;
        return;
    }

    const Angle distance = entry.current < target ? target - entry.current : entry.current - target;
    const Angle increment = distance <= step ? distance : step;
    if (entry.current < target) {
        entry.current += increment;
    } else {
        entry.current -= increment;
    }
    writeServoAngle(servoIndex, entry.current);

    entry.moving = entry.current != entry.target;
    if (entry.moving) {
        entry.nextStepAt = now + delayMs;
    }
}

void AJP::updateMotions(uint32_t now) {
    for (uint8_t i = 0; i < servoCount_; ++i) {
        ServoEntry& entry = servos_[i];
        if (!entry.moving || static_cast<int32_t>(now - entry.nextStepAt) < 0) {
            continue;
        }

        const Angle distance = entry.current < entry.target ? entry.target - entry.current : entry.current - entry.target;
        const Angle increment = distance <= entry.step ? distance : entry.step;
        if (entry.current < entry.target) {
            entry.current += increment;
        } else {
            entry.current -= increment;
        }
        writeServoAngle(i, entry.current);

        entry.moving = entry.current != entry.target;
        if (entry.moving) {
            entry.nextStepAt = now + entry.delayMs;
        }
    }
}

void AJP::writeServoAngle(uint8_t servoIndex, Angle angle) {
    ServoEntry& entry = servos_[servoIndex];
    if (!entry.attached || entry.maximum == entry.minimum) {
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

void AJP::printAngle(Angle angle) {
    if (stream_ == nullptr) {
        return;
    }
    const uint32_t whole = angle / 100UL;
    const uint8_t fraction = static_cast<uint8_t>(angle % 100UL);
    if (whole < 100UL) {
        stream_->print('0');
    }
    if (whole < 10UL) {
        stream_->print('0');
    }
    printUnsigned(whole);
    stream_->print('.');
    if (fraction < 10U) {
        stream_->print('0');
    }
    stream_->print(static_cast<unsigned int>(fraction));
}

void AJP::printUnsigned(uint32_t value) {
    if (stream_ != nullptr) {
        stream_->print(value);
    }
}

int16_t AJP::findServo(const char* name) const {
    if (name == nullptr) {
        return -1;
    }
    for (uint8_t i = 0; i < servoCount_; ++i) {
        if (strcmp(servos_[i].name, name) == 0) {
            return static_cast<int16_t>(i);
        }
    }
    return -1;
}

int16_t AJP::findFunction(const char* name) const {
    if (name == nullptr) {
        return -1;
    }
    for (uint8_t i = 0; i < functionCount_; ++i) {
        if (functions_[i].registered && strcmp(functions_[i].name, name) == 0) {
            return static_cast<int16_t>(i);
        }
    }
    return -1;
}

bool AJP::copyAndValidateName(const char* source, char* destination, bool functionName) {
    if (source == nullptr || destination == nullptr) {
        reportConfigurationError(ErrorInvalidName);
        return false;
    }

    const size_t length = strlen(source);
    if (length == 0) {
        reportConfigurationError(ErrorInvalidName);
        return false;
    }
    if (length > JURVO_AJP_MAX_NAME_LENGTH) {
        reportConfigurationError(ErrorNameTooLong);
        return false;
    }

    for (size_t i = 0; i < length; ++i) {
        const char value = source[i];
        if (functionName) {
            if (!((value >= 'a' && value <= 'z') || (value >= 'A' && value <= 'Z'))) {
                reportConfigurationError(ErrorInvalidName);
                return false;
            }
        } else if (value < 'A' || value > 'Z') {
            reportConfigurationError(ErrorInvalidName);
            return false;
        }
    }

    memcpy(destination, source, length + 1);
    return true;
}

void AJP::clearNumber() {
    number_.whole = 0;
    number_.wholeDigits = 0;
    number_.fractionDigits = 0;
    number_.fraction = 0;
    number_.decimalPoint = false;
}

int16_t AJP::appendNumberDigit(char value, bool allowDecimal) {
    if (value < '0' || value > '9') {
        return ErrorInvalidNumber;
    }

    const uint8_t digit = static_cast<uint8_t>(value - '0');
    if (number_.decimalPoint) {
        if (!allowDecimal || number_.fractionDigits >= 2U) {
            return ErrorInvalidNumber;
        }
        number_.fraction = static_cast<uint8_t>(number_.fraction * 10U + digit);
        ++number_.fractionDigits;
        return 0;
    }

    if (number_.wholeDigits >= 10U || number_.whole > (UINT32_MAX - digit) / 10UL) {
        return ErrorNumberOverflow;
    }

    number_.whole = number_.whole * 10UL + digit;
    ++number_.wholeDigits;
    return 0;
}

int16_t AJP::appendNumberPoint() {
    if (number_.decimalPoint || number_.wholeDigits == 0) {
        return ErrorInvalidNumber;
    }
    number_.decimalPoint = true;
    return 0;
}

bool AJP::finishAngleNumber(Angle& result) const {
    if (number_.wholeDigits != 3U) {
        return false;
    }
    if (number_.decimalPoint && number_.fractionDigits != 2U) {
        return false;
    }
    if (!number_.decimalPoint && number_.fractionDigits != 0U) {
        return false;
    }
    result = number_.whole * 100UL + number_.fraction;
    return result <= 99999UL;
}

bool AJP::finishStepNumber(Angle& result) const {
    if (number_.wholeDigits == 0U || number_.wholeDigits > 3U) {
        return false;
    }
    if (number_.decimalPoint && (number_.fractionDigits == 0U || number_.fractionDigits > 2U)) {
        return false;
    }
    if (!number_.decimalPoint && number_.fractionDigits != 0U) {
        return false;
    }

    uint8_t fraction = number_.fraction;
    if (number_.decimalPoint && number_.fractionDigits == 1U) {
        fraction = static_cast<uint8_t>(fraction * 10U);
    }
    result = number_.whole * 100UL + fraction;
    return result > 0 && result <= 99999UL;
}

bool AJP::finishDelayNumber(uint32_t& result) const {
    if (number_.wholeDigits == 0U || number_.decimalPoint || number_.whole > 0x7FFFFFFFUL) {
        return false;
    }
    result = number_.whole;
    return true;
}

void AJP::beginMotion(Scope scope, TargetKind targetKind, MotionMode mode) {
    scope_ = scope;
    targetKind_ = targetKind;
    motionMode_ = mode;
    parsedStep_ = 0;
    parsedDelay_ = 0;
}

void AJP::processServoSuffix(char value) {
    if (value == '!') {
        motionMode_ = MotionInstant;
        parserState_ = StateExpectEnd;
        return;
    }
    if (value == '#') {
        motionMode_ = MotionDefaults;
        parserState_ = StateExpectEnd;
        return;
    }
    if (value == '@') {
        motionMode_ = MotionCustomStep;
        parserState_ = StateMotionAtStart;
        return;
    }
    if (value == '&') {
        motionMode_ = MotionCustomDelay;
        clearNumber();
        parserState_ = StateMotionDelay;
        return;
    }
    reject(ErrorSyntax, value);
}

void AJP::finishServoNameAndReprocess(char value) {
    parserState_ = StateServoAfterName;
    consume(value);
}

void AJP::finishFunctionNameAndReprocess(char value) {
    parserState_ = StateFunctionAfterName;
    consume(value);
}

void AJP::resetFunctionNumber() {
    functionValue_ = 0;
    functionMagnitude_ = 0;
    functionDigits_ = 0;
    functionNegative_ = false;
    functionSignSeen_ = false;
}

bool AJP::appendFunctionNumber(char value) {
    if (value == '-') {
        if (functionSignSeen_ || functionDigits_ != 0U) {
            return false;
        }
        functionSignSeen_ = true;
        functionNegative_ = true;
        return true;
    }

    if (value < '0' || value > '9' || functionDigits_ >= 10U) {
        return false;
    }

    const uint8_t digit = static_cast<uint8_t>(value - '0');
    const uint32_t maximum = functionNegative_ ? 2147483648UL : 2147483647UL;
    if (functionMagnitude_ > (maximum - digit) / 10UL) {
        return false;
    }

    functionMagnitude_ = functionMagnitude_ * 10UL + digit;
    ++functionDigits_;
    return true;
}

bool AJP::finishFunctionNumber(int32_t& result) const {
    if (functionDigits_ == 0U) {
        return false;
    }
    if (functionNegative_) {
        if (functionMagnitude_ == 2147483648UL) {
            result = INT32_MIN;
        } else {
            result = -static_cast<int32_t>(functionMagnitude_);
        }
    } else {
        result = static_cast<int32_t>(functionMagnitude_);
    }
    return true;
}

void AJP::reportConfigurationError(int16_t error) {
    lastError_ = error;
}

}
