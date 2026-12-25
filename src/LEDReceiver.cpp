/*
 * SPDX-FileCopyrightText: 2025-2026 Juergen Winkler <MobaLedLib@gmx.at>
 * SPDX-License-Identifier: CC-BY-NC-4.0
 *
 * LEDReceiver: This class handles the reception and processing of LED data from WS281x signals.
 * It manages the connection state (Online, Offline, Error, DataMissing, Unknown), detects data changes,
 * and provides methods to access the current state and check for data updates. The class uses a
 * WS281xProcessor instance for low-level signal processing and includes mechanisms for reconnection
 * and error handling.
*/

#include <Arduino.h>
#include "LEDReceiver.h"
#include "WS281xProcessor.h"

LEDReceiver::LEDReceiver(uint8_t* ledData, uint8_t ledsToRead, uint8_t ledsToSkip, uint8_t dataInPin, uint8_t dataOutPin)
    : LEDReceiver(ledData, ledsToRead, ledsToSkip, dataInPin, dataOutPin, true)
{
}

LEDReceiver::LEDReceiver(uint8_t* ledData, uint8_t ledsToRead, uint8_t ledsToSkip, uint8_t dataInPin, uint8_t dataOutPin, bool statusLEDActive)
    : ledData(ledData)
{
    ledDataLen = ledsToRead * 3;
    ledDataPrevious = (uint8_t*)malloc(ledDataLen);
    memset(ledDataPrevious, 0, ledDataLen);

    ledDataBuffer = (uint8_t*)malloc(ledDataLen);
    memset(ledDataBuffer, 0, ledDataLen);

    ledDataReceived = (WS281xBase::RGBLED*)malloc(ledsToRead * sizeof(WS281xBase::RGBLED));

    state = State::Unknown;
    defaultReconnectCycles = DEFAULT_RECONNECT_CYCLES;
    noDataTimeout = DEFAULT_NODATA_TIMEOUT;

    isOnline = false;
    dataChanged = false;
    errorDetected = false;
    dataAvailable = false;
    errorSeen = false;
    reconnectCycles = defaultReconnectCycles;
    lastDataMillis = millis();
    lastErrorMillis = 0;
    dataReceivedMillis = 0;
    dataChangedMillis = 0;

    pWs281xProcessor = new WS281xProcessor();
    pWs281xProcessor->registerReceiveErrorCallback([this]() { this->WS281xProcessor_ReceiveError(); });
    pWs281xProcessor->registerDataReceivedCallback([this]() { this->WS281xProcessor_DataReceived(); });
    pWs281xProcessor->init(dataInPin, DEFAULT_SIDESET_PIN, dataOutPin, ledsToRead, ledsToSkip, WS281xBase::GRB, statusLEDActive);
}

LEDReceiver::~LEDReceiver()
{
    // stop the interrupt handlers first, they access this instance
    if (pWs281xProcessor) 
    {
        delete pWs281xProcessor;
        pWs281xProcessor = nullptr;
    }

    if (ledDataBuffer)
    {
        free(ledDataBuffer);
        ledDataBuffer = nullptr;
    }

    if (ledDataPrevious)
    {
        free(ledDataPrevious);
        ledDataPrevious = nullptr;
    }

    if (ledDataReceived)
    {
      free(ledDataReceived);
      ledDataReceived = nullptr;
    }
}

void LEDReceiver::setReconnectCycles(uint8_t value)
{
    defaultReconnectCycles = value;
}

void LEDReceiver::setNoDataTimeout(uint value)
{
    noDataTimeout = value;
}

LEDReceiver::State LEDReceiver::getState() const
{
    return state;
}

bool LEDReceiver::hasDataChanged()
{
    auto result = dataChanged;
    dataChanged = false;
    return result;
}

void LEDReceiver::loop()
{
    // signed difference, because lastDataMillis is in the future while waiting for stable data after a reconnect
    bool timedOut = noDataTimeout != 0 && (int32_t)(millis() - lastDataMillis) >= (int32_t)noDataTimeout;

    if (errorDetected) 
    {
        // Serial.println("*** errorDetected ***");
        errorDetected = false;
        errorSeen = true;
        lastErrorMillis = millis();
        if (!timedOut) state = State::Error;
    }
    if (timedOut) 
    {
        // without valid data distinguish between incomplete/disturbed data and no data at all
        auto newStatus = State::Offline;
        if (errorSeen && (millis() - lastErrorMillis) < noDataTimeout)
        {
            newStatus = pWs281xProcessor->notEnoughData() ? State::DataMissing : State::Error;
        }
        else errorSeen = false;
        if (state != newStatus)
        {
            state = newStatus;
            isOnline = false;
            pWs281xProcessor->reset();
        }
    }
    else if (pWs281xProcessor->notEnoughData()) 
    {
        // Serial.println("*** notEnoughData ***");
        isOnline = false;
        if (state != State::DataMissing)
        {
            state = State::DataMissing;
        }
    }
    
    pWs281xProcessor->getLEDs(ledDataReceived);
    if (dataAvailable && !errorDetected) 
    {
        dataAvailable = false;
        if (!isOnline) 
        {
            isOnline = true;
            reconnectCycles = defaultReconnectCycles;
            lastDataMillis = millis() + 200;
        }
        if ((int32_t)(millis() - lastDataMillis) >= 0) 
        {
            lastDataMillis = millis();
            for (auto cnt = 0; cnt < (uint8_t)(ledDataLen/3); cnt++)
            {
                ledDataBuffer[cnt * 3] = ledDataReceived[cnt].colors.r;
                ledDataBuffer[cnt * 3 + 1] = ledDataReceived[cnt].colors.g;
                ledDataBuffer[cnt * 3 + 2] = ledDataReceived[cnt].colors.b;
            }
            bool dataSame = memcmp(ledDataBuffer, ledDataPrevious, ledDataLen) == 0;

            if (reconnectCycles > 0) 
            {
                if (dataSame)
                {
                    reconnectCycles--;
                    dataSame = false;
                }
                else
                {
                    memcpy(ledDataPrevious, ledDataBuffer, ledDataLen);
                    reconnectCycles = defaultReconnectCycles;
                }
            }
            if (reconnectCycles == 0)
            {
                if (state != State::Online) 
                {
                    state = State::Online;
                    // initially signal changed data after reconnect
                    dataSame = false;   
                }
                if (!dataSame) 
                {
                    // only here the data are stable and visible for the application
                    memcpy(ledDataPrevious, ledDataBuffer, ledDataLen);
                    memcpy(ledData, ledDataBuffer, ledDataLen);
                    dataChanged = true;
                    dataChangedMillis = millis();
                }
            }
        }
    }
}

void LEDReceiver::setRepeaterLEDHSV(uint8_t hue, uint8_t sat, uint8_t bright)
{
  pWs281xProcessor->setRepeaterLEDHSV(hue, sat, bright);
}

void LEDReceiver::setRepeaterLEDColor(uint8_t r, uint8_t g, uint8_t b)
{
  pWs281xProcessor->setRepeaterLEDColor(r, g, b);
}

void LEDReceiver::DebugOutputLedData()
{
    Serial.print("LED DATA: ");
    for (int i = 0; i < ledDataLen; i++)
    {
        Serial.printf("%2x ", ledData[i]);
    }
    Serial.println();
}

void LEDReceiver::WS281xProcessor_ReceiveError()
{
    errorDetected = true;
}

void LEDReceiver::WS281xProcessor_DataReceived()
{
    dataAvailable = true;
    dataReceivedMillis = millis();
}


