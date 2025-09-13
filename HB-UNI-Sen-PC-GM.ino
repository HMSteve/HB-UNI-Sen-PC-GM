//---------------------------------------------------------
// HB-UNI-SEN-PC-GM Gasuhr-Impulszaehler 2025-09-13 HMSteve (Stephan) 
// https://creativecommons.org/licenses/by-nc-sa/4.0/
// You are free to Share & Adapt under the following terms:
// Give Credit, NonCommercial, ShareAlike
// +++
// AskSin++ 2016-10-31 papa Creative Commons
// HB-UNI-Sensor1 2019-10-09 Tom Major (Creative Commons)
//---------------------------------------------------------

//#define NDEBUG

//---------------------------------------------------------
// define this to read the device id, serial and device type from bootloader section
// #define USE_OTA_BOOTLOADER


#define EI_NOTEXTERNAL
#include <EnableInterrupt.h>
#include <AskSinPP.h>
#include <LowPower.h>
#include <MultiChannelDevice.h>
#include <Register.h>
#include "tmBattery.h"


// unique device radio ID and logic serial
#define cDEVICE_ID      { 0xF8, 0x14, 0x01 }
#define cDEVICE_SERIAL  "SGSENPCGM1"


// pin definitions
#define CONFIG_BUTTON_PIN   8
#define LED_PIN             4
#define BATT_EN_PIN         7
#define BATT_SENS_PIN      A3  
#define S0_COUNTER_PIN      9

// Wh per counter tick 
#define S0_COUNTER_SCALE  10

// Clock options
// CLOCK_SYSCLOCK: 8MHz Quarz an XTAL oder 8MHz int. RC-Oszillator, Sleep Strom ca. 4uA
// CLOCK_RTC:      8MHz int. RC-Oszillator, 32.768kHz Quarz an XTAL, Sleep Strom ca. 1uA
#define CLOCK_RTC


#define BAT_SENSOR tmBatteryResDivExtVref<BATT_SENS_PIN, BATT_EN_PIN, 5700, 3000>


// Schwellwerte für Batteriespannungsmessung
#define BAT_VOLT_LOW        11  // 1.8V
#define BAT_VOLT_CRITICAL   10  // 1.6V


// number of available peers per channel
#define PEERS_PER_CHANNEL 6


// all library classes are placed in the namespace 'as'
using namespace as;

volatile uint32_t _s0counter_isr_counter = 0;

void s0counterISR() {
  _s0counter_isr_counter++;
}

#ifdef CLOCK_SYSCLOCK
#define CLOCK sysclock
#define SAVEPWR_MODE Sleep<>
#elif defined CLOCK_RTC
#define CLOCK rtc
#define SAVEPWR_MODE SleepRTC
#undef seconds2ticks
#define seconds2ticks(tm) (tm)
#else
#error INVALID CLOCK OPTION
#endif

// define all device properties
const struct DeviceInfo PROGMEM devinfo = {
    cDEVICE_ID,        // Device ID
    cDEVICE_SERIAL,    // Device Serial
    { 0xF8, 0x14 },    // Device Model  
    // Firmware Version 
    // die CCU Addon xml Datei ist mit der Zeile <parameter index="9.0" size="1.0" cond_op="E" const_value="0x13" />
    // fest an diese Firmware Version gebunden! cond_op: E Equal, GE Greater or Equal
    // bei Änderungen von Payload, message layout, Datenpunkt-Typen usw. muss die Version an beiden Stellen hochgezogen werden!
    0x10,                        
    as::DeviceType::PowerMeter,  // Device Type, see AskSin Device.h
    { 0x01, 0x01 }               // Info Bytes
};

// Configure the used hardware
typedef AvrSPI<10, 11, 12, 13>                 SPIType;
typedef Radio<SPIType, 2>                      RadioType;
typedef StatusLed<LED_PIN>                     LedType;
typedef AskSin<LedType, BAT_SENSOR, RadioType> BaseHal;

class Hal : public BaseHal {
public:
    void init(const HMID& id)
    {
        BaseHal::init(id);
#ifdef CLOCK_RTC
        rtc.init();    // init real time clock - 1 tick per second
#endif
        // measure battery every 12h
        battery.init(seconds2ticks(12UL * 60 * 60), CLOCK); 
        battery.low(BAT_VOLT_LOW);
        battery.critical(BAT_VOLT_CRITICAL);
    }

    bool runready() { return CLOCK.runready() || BaseHal::runready(); }
} hal;

class WeatherEventMsg : public Message {
public:
    void init(uint8_t msgcnt, uint32_t s0Count, uint16_t currentPower, uint16_t batteryVoltage, bool batLow)
    {

        uint8_t bl = 0;
        if (batLow == true) {
            bl = 0x80;    // set bat low bit
        }

        // als Standard wird BCAST gesendet um Energie zu sparen, siehe Beschreibung unten.
        // Bei jeder 20. Nachricht senden wir stattdessen BIDI|WKMEUP, um eventuell anstehende Konfigurationsänderungen auch
        // ohne Betätigung des Anlerntaster übernehmen zu können (mit Verzögerung, worst-case 20x Sendeintervall).
        uint8_t flags = BCAST;
        if ((msgcnt % 20) == 1) {
            flags = BIDI | WKMEUP;
        }
        Message::init(19, msgcnt, 0x70, flags, bl, 0);

        // Message Length (first byte param.): 11 + payload
        //  1 Byte payload -> length 12
        // 12 Byte payload -> length 23
        // max. payload: 17 Bytes (https://www.youtube.com/watch?v=uAyzimU60jw)

        // BIDI|WKMEUP: erwartet ACK vom Empfänger, ohne ACK wird das Senden wiederholt
        // LazyConfig funktioniert, d.h. eine anstehende Conf.Änderung von der CCU wird nach dem nächsten Senden übernommen. Aber erhöhter
        // Funkverkehr wegen ACK
        //
        // BCAST: ohne ACK zu Erwarten, Standard für HM Sensoren.
        // LazyConfig funktioniert nicht, d.h. eine anstehende Conf.Änderung von der CCU muss durch den Config Button am Sensor übernommen
        // werden!!

        // papa:
        // BIDI - fordert den Empfänger auf ein Ack zu schicken. Das wird auch zwingend für AES-Handling gebraucht. BCAST - signalisiert
        // eine Broadcast-Message. Das wird z.B. verwendet, wenn mehrere Peers vor einen Sensor existieren. Es wird dann an einen Peer
        // gesndet und zusätzlich das BCAST-Flag gesetzt. So dass sich alle die Nachrricht ansehen. Ein Ack macht dann natürlich keinen Sinn
        // - es ist ja nicht klar, wer das senden soll.
        //
        // WKMEUP - wird für LazyConfig verwendet. Ist es in einer Message gesetzt, so weiss
        // die Zentrale, dass das Geräte noch kurz auf weitere Nachrichten wartet. Die Lib setzt diese Flag für die StatusInfo-Message
        // automatisch. Außerdem bleibt nach einer Kommunikation der Empfang grundsätzlich für 500ms angeschalten.

        // S0 counter value
        pload[0] = (s0Count >> 24) & 0xff;
        pload[1] = (s0Count >> 16) & 0xff;
        pload[2] = (s0Count >> 8) & 0xff;
        pload[3] = s0Count & 0xff;  
        // current power
        pload[4] = (currentPower >> 8) & 0xff;
        pload[5] = currentPower & 0xff;              
        // battery voltage
        pload[6] = (batteryVoltage >> 8) & 0xff;
        pload[7] = batteryVoltage & 0xff;
    }
};

// die "freien" Register 0x20/21 werden hier als 16bit memory für das Update
// Intervall in Sek. benutzt siehe auch hb-uni-sensor1.xml, <parameter
// id="Sendeintervall"> 
DEFREGISTER(Reg0, MASTERID_REGS, DREG_LEDMODE, DREG_LOWBATLIMIT, DREG_TRANSMITTRYMAX, 0x20, 0x21)
class SensorList0 : public RegList0<Reg0> {
public:
    SensorList0(uint16_t addr)
        : RegList0<Reg0>(addr)
    {
    }

    bool     updIntervall(uint16_t value) const { return this->writeRegister(0x20, (value >> 8) & 0xff) && this->writeRegister(0x21, value & 0xff); }
    uint16_t updIntervall() const { return (this->readRegister(0x20, 0) << 8) + this->readRegister(0x21, 0); }

    void defaults()
    {
        clear();
        ledMode(1);
        lowBatLimit(BAT_VOLT_LOW);
        transmitDevTryMax(6);
        updIntervall(10);
    }
};



DEFREGISTER(Reg1, 0x01, 0x02, 0x03, 0x04, 0x05)
class SensorList1 : public RegList1<Reg1> {
  public:
    SensorList1 (uint16_t addr) : RegList1<Reg1>(addr) {}

    bool useOffset (uint8_t value) const {
      return this->writeRegister(0x01, value);
    }
    
    uint8_t useOffset () const {
      return (this->readRegister(0x01, 0));
    }

    bool WhOffset (uint32_t value) const {
      return this->writeRegister(0x02, (value >> 24) & 0xff) && this->writeRegister(0x03, (value >> 16) & 0xff) && this->writeRegister(0x04, (value >> 8) & 0xff) && this->writeRegister(0x05, value & 0xff);
    }
    
    uint32_t WhOffset () const {
      return ((uint32_t)this->readRegister(0x02, 0) << 24) + ((uint32_t)this->readRegister(0x03, 0) << 16) + ((uint32_t)this->readRegister(0x04, 0) << 8) +  (uint32_t)this->readRegister(0x05, 0);
    }
    

    void defaults () {
      clear();
      useOffset(0); 
      WhOffset(0);     
    }

};



class WeatherChannel : public Channel<Hal, SensorList1, EmptyList, List4, PEERS_PER_CHANNEL, SensorList0>, public Alarm {

    WeatherEventMsg msg;

    uint32_t s0Count;
    uint16_t currentPower;
    uint16_t batteryVoltage;
    bool     regularWakeUp;
    uint32_t s0CountPrev;    


public:
    WeatherChannel()
        : Channel()
        , Alarm(seconds2ticks(60))
        , s0Count(0)
        , currentPower(0)
        , batteryVoltage(0)
        , regularWakeUp(true)
        , s0CountPrev(0)
    {
    }
    virtual ~WeatherChannel() {}

    virtual void trigger(AlarmClock& clock)
    {
        measure();
        uint8_t msgcnt = device().nextcount();
        msg.init(msgcnt, s0Count, currentPower, batteryVoltage, device().battery().low());
        if (msg.flags() & Message::BCAST) {
          device().broadcastEvent(msg, *this);
        }
        else
        {
          device().sendPeerEvent(msg, *this);
        }
         // reactivate for next measure
        uint16_t updCycle = this->device().getList0().updIntervall();
        set(seconds2ticks(updCycle));
        clock.add(*this);
        regularWakeUp = true;
    }


    void measure(){
      // S0 counter
       if (_s0counter_isr_counter > (0xFFFFFFFF / S0_COUNTER_SCALE)) {
        _s0counter_isr_counter = 0;
       }
       s0Count = S0_COUNTER_SCALE * _s0counter_isr_counter;
       DPRINT(F("COUNTER     : ")); DDECLN(_s0counter_isr_counter);
       DPRINT(F("Liter       : ")); DDECLN(s0Count);

       // current power
       currentPower = (s0Count - s0CountPrev) * (3600 / this->device().getList0().updIntervall());
       s0CountPrev = s0Count;
       
       // battery
       batteryVoltage = device().battery().current();    // BatteryTM class, mV resolution
    }

    void initSensors()
    {
       _s0counter_isr_counter = 0;
       DPRINTLN(F("Pulse counter initialised."));
       DPRINT(F("Serial: "));
       DPRINTLN(cDEVICE_SERIAL);
    }

    void setup(Device<Hal, SensorList0>* dev, uint8_t number, uint16_t addr)
    {
        Channel::setup(dev, number, addr);
        initSensors();
        set(seconds2ticks(5));    // first message in 5 sec.
        CLOCK.add(*this);
    }

    void configChanged()
    {
        DPRINTLN(F("Config changed: List1"));
        if (this->getList1().useOffset()) 
        {
          DPRINT("Setting Wh Offset to ");
          DPRINTLN(this->getList1().WhOffset());
          _s0counter_isr_counter = getList1().WhOffset() / S0_COUNTER_SCALE;
          //this->getList1().useOffset(0);
        } else {
          DPRINT("Offset NOT to be used : ");
          DPRINTLN(this->getList1().WhOffset());         
        }
    }

    uint8_t status() const { return 0; }

    uint8_t flags() const { return 0; }
};

class SensChannelDevice : public MultiChannelDevice<Hal, WeatherChannel, 1, SensorList0> {
public:
    typedef MultiChannelDevice<Hal, WeatherChannel, 1, SensorList0> TSDevice;
    SensChannelDevice(const DeviceInfo& info, uint16_t addr)
        : TSDevice(info, addr)
    {
    }
    virtual ~SensChannelDevice() {}

    virtual void configChanged()
    {
        TSDevice::configChanged();
        DPRINTLN(F("Config Changed: List0"));

        uint8_t ledMode = this->getList0().ledMode();
        DPRINT(F("ledMode: "));
        DDECLN(ledMode);

        uint8_t lowBatLimit = this->getList0().lowBatLimit();
        DPRINT(F("lowBatLimit: "));
        DDECLN(lowBatLimit);
        battery().low(lowBatLimit);

        uint8_t txDevTryMax = this->getList0().transmitDevTryMax();
        DPRINT(F("transmitDevTryMax: "));
        DDECLN(txDevTryMax);

        uint16_t updCycle = this->getList0().updIntervall();
        DPRINT(F("updCycle: "));
        DDECLN(updCycle);
    }
};

SensChannelDevice               sdev(devinfo, 0x20);
ConfigButton<SensChannelDevice> cfgBtn(sdev);

void setup()
{
    DINIT(57600, ASKSIN_PLUS_PLUS_IDENTIFIER);
    sdev.init(hal);
    buttonISR(cfgBtn, CONFIG_BUTTON_PIN);
    sdev.initDone();

    pinMode(S0_COUNTER_PIN, INPUT_PULLUP);
    if ( digitalPinToInterrupt(S0_COUNTER_PIN) == NOT_AN_INTERRUPT ) 
      enableInterrupt(S0_COUNTER_PIN, s0counterISR, FALLING); 
    else 
      attachInterrupt(digitalPinToInterrupt(S0_COUNTER_PIN), s0counterISR, FALLING);
     
}

void loop()
{
    bool worked = hal.runready();
    bool poll   = sdev.pollRadio();
    if (worked == false && poll == false) {
        // deep discharge protection
        // if we drop below critical battery level - switch off all and sleep forever
        if (hal.battery.critical()) {
            // this call will never return
            hal.activity.sleepForever(hal);
        }
        // if nothing to do - go sleep
        hal.activity.savePower<SAVEPWR_MODE>(hal);
    }
}
