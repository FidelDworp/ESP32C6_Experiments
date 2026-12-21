# Zelf leren en experimenteren: een leertraject voor Maarten

*Van papa (Filip, FiDel). Dit leertraject hoort bij [SCHuur: hoe ze slim werkt](https://claude.ai/artifact/N2LbdR1Zkx2U8VWciCiRHu), de uitleg over hoe de SCHuur werkt (ook als kopie in [Zarlardinge-Home-Automation](https://github.com/FidelDworp/Zarlardinge-Home-Automation/blob/main/docs/UITLEG_VOOR_MAARTEN.md)). Daar staan ook de woordenlijst en de uitleg over het shield, de sensoren en de controllers. Dit document staat in deze repo, bij de andere experimenten.*

> **Work in progress.** Ik werk dit traject bij als jij of ik iets nieuws leren. Ik help je altijd graag om het onder de knie te krijgen: bel me, of kom langs.

Je hoeft de SCHuur niet te begrijpen om zelf te beginnen. Begin klein, op je eigen tafel, los van alles wat hier draait. Elke stap werkt op zich, en je kunt stoppen wanneer je wilt.

## De bouwstenen

Een **ESP32** is een computertje zo groot als een luciferdoosje, met Wi-Fi, voor een paar euro. Het heeft **pinnen** waarop je sensoren en schakelaars aansluit. Je schrijft een programma op je laptop en zet het er via een USB-kabel op. Daarna draait het altijd, ook na een stroompanne. In de SCHuur gebruik ik de **ESP32-C6**.

| Sensor | Meet |
| --- | --- |
| DS18B20 | Temperatuur, heel nauwkeurig; meerdere op één draad |
| DHT22 | Temperatuur en luchtvochtigheid |
| SCD41 | CO2: hoe muf de lucht is |
| PIR | Beweging |
| LDR | Licht: is het dag of nacht? |

| Actuator | Hoe |
| --- | --- |
| Verlichting | Ledstrips met adresseerbare ledjes, of PowerPixels voor zware lampen |
| Ventilatie | Een PWM-signaal, omgezet naar 0–10 V |
| Pompen en kleppen | Relais |

Een programma voor een ESP32 heet een **sketch**. Je schrijft het in C++ in de gratis **Arduino IDE**. Een sketch doet bijna altijd hetzelfde, telkens opnieuw: sensoren lezen, beslissen, iets aansturen, en de toestand tonen op een webpagina.

## Wat je nodig hebt

- **Een ESP32-C6-DevKitM-1** (32 pinnen, 16 MB). Hetzelfde bordje als in de SCHuur, dus het past in mijn shield.
- **Een Zarlar shield van mij.** Daarop zit de voeding met een zekering en zitten de stekkers al juist. Zo kun je weinig kapotmaken.
- **Een USB-kabel** en je MacBook (of Windows-pc) met de gratis **Arduino IDE 2**.
- Later: een **sense box** (temperatuur, vocht, beweging, licht), een **PowerPixel** met een 12V-ledlampje, en een kleine 12V-adapter. Vraag gerust wat ik in mijn werkplaats heb liggen: daar ligt een heel arsenaal.

Alles op dat shield werkt op 5 of 12 V. Er komt geen 230 V aan te pas.

![Mijn eerste ESP32 experimenten (Sept2024)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/mijn_eerste_esp32_experimenten_sept2024.jpg)

*Mijn eigen eerste stappen met de ESP32, in september 2024.*

![ESP32 experimenteershield met voeding](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/esp32_experimenteershield_met_voeding.jpg)

*Een shield om mee te experimenteren, met een eigen voeding.*

![Oudere ESP32 module op zijn shield voor experimentjes](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/oudere_esp32_module_op_zijn_shield_voor_experimentjes.jpg)

*Een oudere ESP32-module op zijn shield, voor kleine proefjes.*

![Collectie ESP32 controllers om te experimenteren](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/collectie_esp32_controllers_om_te_experimenteren.jpg)

*Mijn verzameling ESP32-bordjes om mee te experimenteren. Je mag er gerust uit kiezen.*

## Experimenten, van eenvoudig naar moeilijker

Begin bij stap 1 en ga pas verder als een stap lukt. Elke stap bouwt voort op de vorige. Er zijn vier trappen: eerst het bordje leren kennen, dan sensoren lezen, dan licht en schakelen, en tot slot werken zoals mijn controllers. Alles wat je nodig hebt, krijg je van mij.

| Stap | Experiment | Wat je leert | Wat je nodig hebt |
| --- | --- | --- | --- |
| **Trap 1** | **Het bordje leren kennen** |  |  |
| 1 | Een ledje laten knipperen (Blink) | Een sketch uploaden en de Serial Monitor gebruiken | ESP32-C6 en een USB-kabel |
| 2 | Wifi-test | Verbinden met de wifi, MAC- en IP-adres | ESP32-C6 en een USB-kabel |
| 3 | Zelftest van een bordje | Wat een pin kan: uitgang, ingang, analoog, dimmen | ESP32-C6 en een USB-kabel |
| 4 | Alle pinnen met ledjes | Welke pin waar zit op het bordje | ESP32-C6 en een Freenove-breakoutbord |
| **Trap 2** | **Een sensor lezen** |  |  |
| 5 | Temperatuursensoren zoeken | Een bus met adressen, en een pull-upweerstand | DS18B20’s, 4,7 kΩ, breadboard |
| 6 | Temperaturen uitlezen | Een library gebruiken, fouten opvangen met een CRC | Dezelfde opstelling |
| 7 | De ultrasone slinger (Leon) | Een tijd meten, 5 V veilig naar 3,3 V, een live webpagina | ESP32 WROOM, HC-SR04, 1 kΩ en 2 kΩ |
| 8 | De dubbele afstandssensor (Leon) | Een spanning meten (analoog), een datasheet lezen | Erbij: Sharp-sensor en 10 µF |
| **Trap 3** | **Licht en schakelen** |  |  |
| 9 | De sense box op het shield | Mijn eigen stekkers en sensoren, een eigen webpagina | Shield en sense box |
| 10 | De volgorde van pixels | Adresseerbare pixels en hun 5V-voeding | Ledmatrix of pixelstrip, 5V-voeding |
| 11 | Een lamp schakelen | Een PowerPixel aansturen: aan, uit, dimmen | PowerPixel, 12V-lampje, 12V-adapter |
| **Trap 4** | **Zoals mijn controllers** |  |  |
| 12 | Updaten zonder kabel (OTA) | Een nieuwe versie via de browser zetten | Je bordje van stap 9 |
| 13 | De zonneboiler simuleren (Leon) | Regeltechniek: hoe een PID een pomp stuurt | Alleen een browser |
| 14 | Mijn echte controllers lezen | De `/json` van een controller, je eigen ventilatie | Je laptop |

**Voor je begint.** Installeer de **Arduino IDE 2** (arduino.cc). Voeg de ESP32-borden toe: bij *Instellingen → Additional boards manager URLs* het adres van Espressif, daarna in de *Boards Manager* “esp32” installeren. Kies als board *ESP32C6 Dev Module*. De sketches staan in twee repo’s: mijn testsketches in [ESP32C6\_Experiments](https://github.com/FidelDworp/ESP32C6_Experiments), en de projecten van Leon in [Games-with-kids/Leon](https://github.com/FidelDworp/Games-with-kids/tree/main/Leon). Elke sketch staat in een eigen map: open die map in de Arduino IDE. Staat er `JOUW_WIFI_SSID` en `JOUW_WIFI_WACHTWOORD` in een sketch, vul dan je eigen wifi in, en zet je wachtwoord nooit terug op GitHub.

**Alle sketches en oefeningen op een rij.** Elke sketch staat in een eigen map, die de Arduino IDE meteen opent.

| Wat | Waar |
| --- | --- |
| Mijn testsketches (stappen 1 tot 6 en 10) | [ESP32C6_Experiments](https://github.com/FidelDworp/ESP32C6_Experiments): [ESP32_WIFI-Test](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32_WIFI-Test), [ESP32-C6_PIN_SELFTEST](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32-C6_PIN_SELFTEST), [ESP32C6_TEST](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32C6_TEST), [ESP32C6_DS18B20_ID-scanner](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32C6_DS18B20_ID-scanner), [ESP32_DS18B20_TEST](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32_DS18B20_TEST), [Pixel_sequence_Test](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/Pixel_sequence_Test) |
| Leons oefenprojecten (stappen 7, 8 en 13) | [Games-with-kids/Leon](https://github.com/FidelDworp/Games-with-kids/tree/main/Leon) ([overzicht](https://github.com/FidelDworp/Games-with-kids/blob/main/Leon/README.md)) |
| De ultrasone slinger | [sketch](https://github.com/FidelDworp/Games-with-kids/tree/main/Leon/Ultrasoon_Slinger/Ultrasoon_Slinger_v0) · [uitleg met bedrading](https://fideldworp.github.io/Games-with-kids/Leon/Ultrasoon_Slinger/Ultrasoon_Slinger_README.html) |
| De dubbele afstandssensor | [sketch](https://github.com/FidelDworp/Games-with-kids/tree/main/Leon/Dubbele_Afstand-Sensor) |
| De zonneboiler simuleren | [in je browser](https://fideldworp.github.io/Games-with-kids/Leon/ECO_Digital_Twin/ECO_Digital_Twin.html) · [uitleg](https://fideldworp.github.io/Games-with-kids/Leon/ECO_Digital_Twin/ECO_Digital_Twin_README.html) |
| Spelletjes met de kinderen (webpagina's, geen ESP32) | [Games-with-kids](https://fideldworp.github.io/Games-with-kids/) |

### Trap 1: het bordje leren kennen

Hier sluit je niets aan, of alleen een bordje met ledjes. Je kunt niets kapotmaken.

**1. Een ledje laten knipperen.** Open *Bestand → Voorbeelden → Basics → Blink* en upload die via USB. Open de *Serial Monitor* (115200) om te zien wat het bordje vertelt.

- **Wat je leert:** de weg van sketch naar bordje. Lukt dit, dan werken je kabel, je IDE en je bordje.

**2. Wifi-test** ([`ESP32_WIFI-Test`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32_WIFI-Test)). De sketch draait één keer bij het opstarten. Ze verbindt met de wifi (en geeft na 10 seconden op), en toont dan het type chip, de kloksnelheid, het geheugen, het MAC-adres en het IP-adres.

- **Waarom ik ze maakte:** bij elke nieuwe ESP32 kijk ik eerst of hij goed met de wifi verbindt, en noteer ik zijn MAC-adres.
- **Wat je leert:** hoe een bordje op je netwerk komt, en wat een MAC- en IP-adres is.

**3. Zelftest van een bordje** ([`ESP32-C6_PIN_SELFTEST`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32-C6_PIN_SELFTEST)). Een volledige test zonder iets aan te sluiten. Ze test de wifi, de chip en het geheugen. Dan test ze 14 pinnen: elke pin moet hoog en laag kunnen, en de interne weerstand moet werken. Daarna volgen de analoge ingangen (ADC) en het dimmen met PWM. Op het einde staat een rapport: “ALLES GOED” of de afwijkingen. GPIO16 en 17 slaat ze over, want die zijn voor de USB-verbinding.

- **Waarom ik ze maakte:** ik kocht 10 ESP32-C6-bordjes tegelijk. Hiermee test ik ze snel na elkaar voor ik er een op een shield zet.
- **Wat je leert:** wat een pin allemaal kan: uitgang, ingang, ingang met interne weerstand, analoog meten en dimmen.

**4. Alle pinnen met ledjes** ([`ESP32C6_TEST`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32C6_TEST)). Je typt eerst of je een bordje van 30 of 32 pinnen hebt, en hoeveel seconden elke pin moet knipperen. Dan zoekt ze de wifi-netwerken in de buurt en toont ze de info van de chip. Daarna knippert elke pin om de beurt, in de volgorde van het bordje. Op het einde toont het ingebouwde ledje (GPIO8) een regenboog.

- **Waarom ik ze maakte:** er zijn twee versies van het ESP32-C6-bordje, met de pinnen op een andere plaats. Op een breakoutbord van Freenove zit bij elke pin een ledje. Zo zie ik meteen of elke pin werkt, en welke versie ik heb.
- **Wat je leert:** welk pinnummer waar op het bordje zit. Dat heb je nodig voor alles wat volgt.

### Trap 2: een sensor lezen

Nu sluit je zelf iets aan op een breadboard. Alles werkt op 3,3 of 5 V.

**5. Temperatuursensoren zoeken** ([`ESP32C6_DS18B20_ID-scanner`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32C6_DS18B20_ID-scanner)). Ze zoekt op GPIO3 alle DS18B20-temperatuursensoren en toont het unieke adres van elke sensor (8 bytes, beginnend met 0x28). Vindt ze niets, dan zegt ze wat je moet nakijken: de weerstand van 4,7 kΩ, de draden en de pin.

- **Waarom ik ze maakte:** op één draad (de T-BUS) kunnen veel sensoren hangen, elk met een eigen adres, zoals een huisnummer. Om ze apart uit te lezen moest ik die adressen kennen. Dit was mijn eerste sketch van Claude.
- **Wat je leert:** wat een bus is, en waarom een pull-upweerstand nodig is.

**6. Temperaturen uitlezen** ([`ESP32_DS18B20_TEST`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/ESP32_DS18B20_TEST)). Elke 2 seconden leest ze 6 sensoren uit, met de adressen die de scanner vond. Eerst vraagt ze alle sensoren tegelijk om te meten, dan leest ze ze één voor één. Ze controleert elk antwoord met een controlegetal (CRC), zodat een storing geen foute temperatuur geeft. Vervang de adressen in de sketch door die van jouw sensoren.

- **Waarom ik ze maakte:** de gewone OneWire-library werkte niet op de ESP32-C6. Ik heb veel AI’s om hulp gevraagd. Met de library **OneWireNg** en de commando’s van de sensor zelf lukte het wel. Mijn controllers zoeken de sensoren nu zelf, maar hier zie je hoe het onder de motorkap werkt.
- **Wat je leert:** een library installeren, met een sensor “praten”, en fouten opvangen. Je ziet ook waarom `millis()` beter is dan `delay()`.

**7. De ultrasone slinger** (project van Leon, [`Ultrasoon_Slinger_v0`](https://github.com/FidelDworp/Games-with-kids/tree/main/Leon/Ultrasoon_Slinger/Ultrasoon_Slinger_v0)). Je hangt een gewichtje aan een touw en zet er een ultrasone afstandssensor voor, een **HC-SR04**. De ESP32 meet elke 150 ms de afstand en toont die als live grafiek op een webpagina, die je op je gsm opent via `http://leonlab.local`.

- **Let op:** dit project draait op een gewone **ESP32 WROOM DevKit** (board *ESP32 Dev Module*), niet op de C6. Je hebt de libraries **ESPAsyncWebServer** en **AsyncTCP** nodig.
- **Hoe de sensor werkt:** de ESP32 geeft een puls van 10 µs op TRIG. De sensor stuurt dan een geluidsgolf uit die je niet hoort. Zolang die onderweg is, staat ECHO hoog. Afstand = tijd × 0,0343 cm/µs (de snelheid van geluid), gedeeld door 2, want het geluid gaat heen en terug.
- **De sketch:** `meetAfstandCm()` geeft de puls en wacht met `pulseIn` op de echo. `setup()` verbindt met de wifi en start een webserver: op `/` staat de pagina, op `/data` de laatste meting als JSON, bijvoorbeeld `{"afstand_cm": 23.4}`. `loop()` meet elke 150 ms en gooit foute metingen weg. De pagina zelf staat in `index_html.h`: een stukje JavaScript vraagt telkens `/data` op en tekent de curve.
- **Veiligheid:** ECHO geeft 5 V terug, en een ESP32-pin verdraagt maar 3,3 V. Daarom gaat ECHO door een **spanningsdeler** van 1 kΩ en 2 kΩ: 5 V × 2/3 = 3,3 V. Dat is de gouden regel van de domotica.
- **Wat je leert:** een tijd meten, een te hoge spanning veilig maken, en metingen tonen op een eigen webpagina. Dat laatste doen al mijn controllers.
- **Waar Leon stopte:** meten en tonen werkt. Het rekenwerk moest nog komen: hoe lang duurt één slingering (de periode), en hoe snel wordt de uitwijking kleiner (de demping)? Vergelijk je periode met T = 2π √(L/g), met L de lengte van het touw.

**8. De dubbele afstandssensor** (project van Leon, [`Dubbele_Afstand-Sensor`](https://github.com/FidelDworp/Games-with-kids/tree/main/Leon/Dubbele_Afstand-Sensor)). Dezelfde opstelling met een tweede sensor: een **Sharp GP2Y0A710K0F**, die met infrarood licht meet, van 1 tot 5,5 m. De Sharp geeft geen puls maar een **spanning**: hoe verder het voorwerp, hoe lager. Die gaat rechtstreeks naar GPIO36, want ze blijft onder 3,3 V. `meetAfstandIrCm()` leest de spanning in millivolt en rekent met de formule uit de datasheet: afstand = 137500 / (mV − 1125). `/data` geeft nu twee waarden. Tip: zet een condensator van 10 µF tussen VCC en GND, vlak bij de Sharp.

- **Wat je leert:** het verschil tussen een sensor die een **tijd** meet en een die een **spanning** geeft, hoe je een datasheet gebruikt, en twee meetmethodes naast elkaar vergelijken.

### Trap 3: licht en schakelen

Nu werk je met mijn shield en met 5 en 12 V, zoals in de SCHuur. Er komt geen 230 V aan te pas.

**9. De sense box op het shield.** Zet je ESP32-C6 op mijn shield, steek een sense box in de RoomSense-bus en lees de temperatuur, de beweging en het licht uit. Laat het bordje een pagina tonen met die waarden, en open die op je gsm. De sketch schrijf je hier zelf, met hulp van Gemini en de voorbeelden van stap 6 en 7. Ik help je graag.

- **Wat je leert:** hoe mijn RJ45-stekkers en sensoren werken (zie “Mijn eigen ontwerpen” in [SCHuur: hoe ze slim werkt](https://claude.ai/artifact/N2LbdR1Zkx2U8VWciCiRHu)), en je eerste eigen sketch.

![Simulatiebord voor ROOMS](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/simulatiebord_voor_rooms.jpg)

*Mijn simulatiebord voor de kamers: zo test ik de ROOM-sketch op tafel, zonder echte kamer.*

**10. De volgorde van pixels** ([`Pixel_sequence_Test`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/Pixel_sequence_Test)). Ze laat op GPIO4 elke pixel van een ledmatrix één voor één 5 seconden groen branden. De Serial Monitor zegt welk nummer brandt, en jij noteert in welke kolom en rij dat is. Op het einde volgt een kleine regenboog. Je hebt de library **Adafruit NeoPixel** nodig.

- **Waarom ik ze maakte:** in een matrix lopen de pixels vaak “slingerend” (serpentine): de eerste rij van links naar rechts, de volgende van rechts naar links. Om tekst of een grafiekje te tonen op een matrix van 12 × 4 moest ik weten waar elk nummer zit.
- **Wat je leert:** hoe adresseerbare pixels werken (één datadraad voor allemaal), en dat ze een eigen 5V-voeding nodig hebben.

**11. Een lamp schakelen.** Hang een PowerPixel met een 12V-lampje aan de pixel-line van het shield, en bedien het van op je webpagina: aan, uit, dimmen. Voor de sketch is een PowerPixel gewoon een pixel.

- **Wat je leert:** hoe bijna alle lampen in de SCHuur geschakeld worden. Zie ook “Licht zonder domotica”.

### Trap 4: zoals mijn controllers

**12. Updaten zonder kabel (OTA).** Voeg een pagina `/update` toe aan je sketch van stap 9, en zet een nieuwe versie op het bordje via de browser, zoals bij mijn controllers.

- **Wat je leert:** hoe ik mijn controllers bijwerk zonder ze uit de kast te halen.

**13. De zonneboiler simuleren** (project van Leon, [ECO Digital Twin](https://fideldworp.github.io/Games-with-kids/Leon/ECO_Digital_Twin/ECO_Digital_Twin.html)). Dit is geen sketch maar een webpagina die je in elke browser opent. Ze simuleert onze zonneboiler: de collector op het dak, de pomp en de boiler. Je past de instellingen van de regeling (de **PID**) aan en ziet wat er gebeurt, zonder aan de echte installatie te komen. In [`algoritme_samenvatting.txt`](https://github.com/FidelDworp/Games-with-kids/blob/main/Leon/ECO_Digital_Twin/algoritme_samenvatting.txt) staat de pompregeling in fasen: vroegstart of opwarmen, dan een PID rond 2,5 °C temperatuurverschil, en afbouwen en stoppen als er geen warmte meer komt. Twee beveiligingen gaan altijd voor: geen pomp als het water vanzelf rondloopt (thermosifon), en de pomp op vol vermogen vanaf 90 °C.

- **Wat je leert:** regeltechniek, het hart van de HVAC en de ECO-boiler. Deze stap kun je ook al eerder doen: je hebt alleen een browser nodig.

**14. Mijn echte controllers lezen.** Lees de `/json` van een van mijn controllers (zie “De Terminal op je MacBook” hieronder, oefening 3), of kijk in de sketch van je eigen ventilatie (hieronder).

- **Wat je leert:** hoe het echte systeem zijn gegevens deelt. Vanaf hier kun je mee verbeteren.

**Voor later.** In ESP32C6\_Experiments staan nog twee dingen. In [`docs/ESP32-C6_ping-optimalisatie.md`](https://github.com/FidelDworp/ESP32C6_Experiments/blob/main/docs/ESP32-C6_ping-optimalisatie.md) staan mijn notities over waarom een controller na een tijdje niet meer antwoordde: de wifi ging slapen om stroom te sparen. In [`old/`](https://github.com/FidelDworp/ESP32C6_Experiments/tree/main/old) staan drie oudere simulaties die zich voordoen als Matter-toestel, om Apple Home uit te proberen. Sinds november 2026 loopt Matter niet meer via de ESP32’s. Ze zijn interessant om te lezen, maar ze zijn groot en vragen speciale instellingen.

## Inspiratie: mijn vroege experimenten

Alles wat in de SCHuur werkt, begon als een klein experiment op tafel. Hier zijn er een paar, van 2014 tot nu. Kijk ze als inspiratie: veel ervan kun je vandaag met een ESP32 en een kant-en-klare module in een avond namaken.

![DHT22 Temp & Humi sensor test (2014)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/dht22_temp_humi_sensor_test_2014.jpg)

*2014: mijn eerste test met een DHT22, een sensor voor temperatuur en vocht. Zo begint het: één sensor, een paar draadjes, een breadboard.*

![SparkBoX experiments (2014)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/sparkbox_experiments_2014.jpg)

*De eerste proeven met de SparkBoX, de kast die later de controller van de badkamer werd.*

![PT1000 sensor TC opamp test (2015)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/pt1000_sensor_tc_opamp_test_2015.jpg)

*Een PT1000 (een temperatuursensor voor hoge temperaturen, zoals in de boiler) uitlezen met een opamp. Vandaag doet een kant-en-klare module dat.*

![Smartec SMT172 Temp sensor test](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/smartec_smt172_temp_sensor_test.jpg)

*Een andere temperatuursensor uitproberen. Vergelijken leert je veel.*

![Particle Spark Core-Relay shield (2016)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/particle_spark_core_relay_shield_2016.jpg)

*Een relais schakelen met een Spark Core, de voorganger van de Photon.*

![Testen van 14 LED lampen 2.5W voor R-BADK (2016)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/testen_van_14_led_lampen_2_5w_voor_r_badk_2016.jpg)

*Eerst testen, dan pas inbouwen: 14 ledlampjes van 2,5 W voor de badkamer.*

![Arduino Nano met OLED display](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/arduino_nano_met_oled_display.jpg)

*Een Arduino Nano met een klein OLED-schermpje. Een schermpje erbij maakt een experiment meteen leuker.*

![2 Oled displays op breadboard w Particle SPARK (2016)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/2_oled_displays_op_breadboard_w_particle_spark_2016.jpg)

*Twee OLED-schermpjes op een breadboard, aan een Spark.*

![Experiment met Particle SPARK controller met SD kaart music box module & LCD display (2017)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/experiment_met_particle_spark_controller_met_sd_kaart_music_box_module.jpg)

*Muziek van een SD-kaartje afspelen, met een LCD-schermpje erbij.*

![PhotoniX met EMIC text-to-speech module](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/photonix_met_emic_text_to_speech_module.jpg)

*Een controller die praat: een module die tekst uitspreekt.*

![PhotoniX met fingerprint module](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/photonix_met_fingerprint_module.jpg)

*Een vingerafdruklezer als proef voor de toegangscontrole.*

![PhotoniX shield met Transmitter 455Mhz module](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/photonix_shield_met_transmitter_455mhz_module.jpg)

*Een radiozendertje, om draadloos iets te bedienen.*

![Experimenten met RADAR sensors ipv PIR sensors en DUST sensor](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/experimenten_met_radar_sensors_ipv_pir_sensors_en_dust_sensor.jpg)

*Radarsensoren in plaats van PIR-bewegingsmelders, en een stofsensor.*

![Experiment voor een status strip wat later de Matrix werd](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/experiment_voor_een_status_strip_wat_later_de_matrix_werd.jpg)

*Een ledstrip als statuslampjes. Daaruit groeide later het Dashboard met 16 × 16 lampjes.*

![Mijn ontwerp voor een Analoog automatisch kippendeurtje (2016)](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/mijn_ontwerp_voor_een_analoog_automatisch_kippendeurtje_2016.jpg)

*Een kippendeurtje dat vanzelf opengaat en sluit, helemaal analoog, zonder computertje.*

![Ontwikkeling van WaterlevelX om nivo van regenwaterputten te meten](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/ontwikkeling_van_waterlevelx_om_nivo_van_regenwaterputten_te_meten.jpg)

*WaterlevelX: het peil van de regenwaterputten meten.*

![Experimenten met RPi april 2018](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/experimenten_met_rpi_april_2018.jpg)

*2018: de eerste proeven met een Raspberry Pi.*

![Eerste test om Photon shield om te vormen naar ESP32](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/eerste_test_om_photon_shield_om_te_vormen_naar_esp32.jpg)

*De eerste test om mijn Photon-shield geschikt te maken voor een ESP32. Zo begon de overstap.*

## Je eigen ventilatie als voorbeeld

Je ventilatie (Begetube 350 R) heeft een ingang van 0 tot 10 V: hoe hoger de spanning, hoe harder ze draait. Een ESP32 maakt een webpagina met een schuifbalk (`http://pwmtest.local`). Hij zet zijn uitgang duizenden keren per seconde aan en uit (PWM), en een AnaBoX maakt daar een rustige spanning van 0–10 V van.

Een eigenaardigheid: **0 V betekent bij deze unit volle kracht.** Daarom start de sketch in een veilige stand en gaat hij nooit onder 0,3 V. Alles over deze controller staat in [HVAC\_WONING](https://github.com/FidelDworp/HVAC_WONING).

![Demo bordje voor maarten voor de ventilatie 0-10V DC regeling](https://raw.githubusercontent.com/FidelDworp/Zarlardinge-Home-Automation/main/docs/fotos/album/demo_bordje_voor_maarten_voor_de_ventilatie_0_10v_dc_regeling.jpg)

*Het demobordje dat ik voor jou maakte: een ESP32 en een AnaBoX die je ventilatie met 0 tot 10 V regelen. Een mooi eerste project om zelf te begrijpen en aan te passen.*

## De Terminal op je MacBook

Met je MacBook heb je nu dezelfde gereedschapskist als ik. Het krachtigste stuk is de **Terminal**: een venster waarin je commando’s typt in plaats van te klikken. Samen met Gemini is dat een superkracht: je vraagt wat je wilt, krijgt een commando, laat het uitleggen en ziet meteen het resultaat.

Open de Terminal met **Cmd + spatie**, typ `Terminal` en druk op Enter. Met **Ctrl + C** stop je altijd een commando dat blijft lopen. Oefening 2 tot 4 werken thuis, op hetzelfde netwerk als de SCHuur.

**Oefening 1: rondkijken.** Typ ze een voor een en vraag Gemini wat ze doen.

```
pwd
ls
cd ~/Downloads
ls -l
cd ~
```

**Oefening 2: leeft de zonneboiler?** Elke regel is een antwoord van de controller, met de tijd in milliseconden.

```
ping 192.168.0.71
```

**Oefening 3: de gegevens van een controller lezen.** Dit haalt dezelfde `/json` op die het Dashboard elke 5 minuten ophaalt.

```
curl http://192.168.0.71/json
```

Plak het resultaat in Gemini en vraag: “Dit komt van de controller van een zonneboiler. Wat zou elke waarde kunnen betekenen?” Vergelijk daarna met de README van [ESP32C6\_ECO-boiler](https://github.com/FidelDworp/ESP32C6_ECO-boiler).

**Oefening 4: live meekijken.** Elke 10 seconden opnieuw, tot je Ctrl + C drukt.

```
while true; do date; curl -s http://192.168.0.71/json; echo; sleep 10; done
```

Vraag Gemini daarna: “Pas dit aan zodat het elke minuut alleen de tijd en één waarde naar een bestand schrijft.” Zo heb je in drie regels je eigen logboek.

**Oefening 5: een repo op je eigen Mac.** De eerste keer vraagt je Mac om de “Command Line Tools” te installeren: zeg ja.

```
cd ~
git clone https://github.com/FidelDworp/ESP32C6_ROOMS.git
cd ESP32C6_ROOMS
grep -rn "SCD41" docs
```

`grep` zoekt in een paar seconden door alle documenten. Met `git pull` haal je later mijn nieuwste versie op.

**Oefening 6: de Raspberry Pi van binnen** (samen met mij). Met `ssh` werk je op de RPi alsof je ervoor zit. Kijk rond met `uptime` (hoe lang draait hij al?) en `df -h` (hoeveel plaats is er nog?).

**Spelregels met AI in de Terminal**

- **Begrijp eerst, voer dan uit.** Vraag altijd: “Wat doet dit commando precies?”
- **Kijken mag altijd** (`ls`, `cat`, `ping`, `curl`, `grep`). Voorzichtig met wat iets wist of verandert: `rm`, `sudo`, of `/settings` en `/update` op een controller van de SCHuur.
- **Twijfel?** Stuur mij het commando eerst.

## Mijn repo’s op GitHub

Al mijn projecten staan openbaar op [github.com/FidelDworp](https://github.com/FidelDworp). Elk project is een **repo**: een online map met alle bestanden en de volledige geschiedenis. Je hebt geen account nodig om te lezen.

- **Bekijken:** elke repo opent met de **README**. Begin daar. Bij elke sketch staat een map `bin/` met de laatste versie, klaar om op een controller te zetten.
- **Downloaden:** één bestand met *Download raw file*; een hele repo met de groene knop *Code → Download ZIP*; of altijd de nieuwste versie met `git clone` en `git pull` (zie oefening 5).
- **Zelf aanpassen:** werk in je eigen kopie, niet in mijn bestanden. Met een gratis GitHub-account klik je op **Fork** en krijg je een eigen kopie. Mijn repo blijft dan ongewijzigd.

## Software op een controller zetten

| Manier | Hoe | Wanneer |
| --- | --- | --- |
| A | Het `.bin`-bestand uit de map `bin/` van de repo downloaden en uploaden op `http://<controller>/update` | Gewone update; lukt in elke browser, ook op je gsm |
| B | Zelf compileren in de Arduino IDE (*Sketch → Export Compiled Binary*) en dat `.bin` uploaden op `/update` | Als je zelf iets aanpaste |
| C | Met de USB-kabel vanuit de Arduino IDE (*Upload*) | De allereerste keer, of als de controller niet meer opstart |

Voor de RPi gaat het anders: daar haalt een klein script de nieuwste versie van GitHub. Details: [DEPLOY](https://github.com/FidelDworp/Zarlardinge-Home-Automation/blob/main/docs/DEPLOY.md).

## Op je MacBook, Windows-pc, Chromebook of Android

| Toestel | Programmeren (Arduino IDE) | Terminal | Een `.bin` op een controller zetten |
| --- | --- | --- | --- |
| **MacBook** | Werkt volledig, net zoals bij mij | App *Terminal*; `ssh` en `git` ingebouwd | Via USB of `/update` |
| **Windows-pc** | Werkt volledig (soms eerst een USB-stuurprogramma, bv. CP210x) | *Terminal* of *PowerShell*; `git` via *Git for Windows* | Via USB of `/update` |
| **Chromebook** | De Arduino Cloud Editor kan compileren, maar niet uploaden naar een ESP32 | Pas na het aanzetten van de Linux-omgeving | Via `/update` (manier A) |
| **Android** | Niet | Een app zoals Termux | Via `/update` (manier A) |

**Kort:** programmeren doe je best op je MacBook. Een nieuwe versie op een controller zetten lukt op elk toestel met een browser.

## Hoe ik met Claude samenwerk

Ik werk elke dag met **Claude**, een AI van Anthropic. Ik gaf Claude schrijftoegang tot mijn GitHub en mijn Google Drive. Daardoor heb ik als het ware een heel team van specialisten: ik ben de architect en de manager, Claude zoekt uit, programmeert en schrijft de documentatie.

Zo gaat een wijziging aan een controller:

1. **Ik vertel wat ik wil**, in gewoon Nederlands, vaak gewoon op mijn gsm.
2. **Claude leest de repo** en het overdrachtsdocument, en stelt eerst een kort plan voor. Onze vaste afspraak: nooit een sketch of script zonder mijn akkoord (“GO”).
3. **Na mijn GO past Claude de sketch aan**: één stap per versie, met het versienummer en een lijst van de wijzigingen bovenaan.
4. **Claude compileert de sketch zelf**, in de cloud, met exact dezelfde library-versies als mijn Arduino IDE. Het `.bin`-bestand komt in de map `bin/` van de repo.
5. **Ik krijg de commando’s voor de Terminal** en zet de nieuwe versie zo rechtstreeks op de controller. Ik hoef de sketch zelfs niet meer te openen in de Arduino IDE.
6. **Ik test in het echt**: de controller draait 48 uur, en in de Google Sheet kijk ik of het geheugen stabiel blijft en of hij niet herstart.
7. **Claude houdt alles bij**: de README’s, de overdrachtsdocumenten en de structuur van mijn repo’s. Ook dit document, en de kopie ervan in de repo.

Zo zien die Terminal-commando’s eruit, hier voor het testbord van de Eetplaats:

```bash
curl -L -o ~/Downloads/room.bin https://raw.githubusercontent.com/FidelDworp/ESP32C6_ROOMS/main/bin/ESP32_C6_ROOM_v3.25.ino.bin
curl -H "Expect:" --max-time 300 -F "update=@$HOME/Downloads/room.bin" http://192.168.0.80/update
```

Het eerste commando haalt het `.bin`-bestand van GitHub naar je map Downloads. Het tweede stuurt het naar de pagina `/update` van de controller, die zichzelf dan bijwerkt en herstart. `-H "Expect:"` is nodig: zonder dat brak de upload af bij zwakke wifi.

**Waarom al die overdrachtsdocumenten?** Elk nieuw gesprek met Claude begint zonder geheugen van het vorige. Het overdrachtsdocument van een repo vertelt de nieuwe Claude in een paar minuten waar we staan, wat de afspraken zijn en wat nog openstaat. Daarom zijn mijn documenten zo opgebouwd, en daarom helpen ze ook jou.

**Wat ik zelf blijf doen:** beslissen wat er gebeurt (de GO), aansluiten en meten, en testen in het echt. Claude ziet mijn kasten niet: wat er echt hangt en hoe het zich gedraagt, moet ik vertellen.

**En Gemini?** Dat weet ik eerlijk gezegd niet: ik werk zelf niet zo met Gemini. Probeer het zelf. Geef Gemini het overdrachtsdocument van een repo en vraag een kleine wijziging. Zoek ook uit of Gemini rechtstreeks in je GitHub kan schrijven en een `.bin` voor je kan maken. De werkwijze zelf werkt met elke AI: eerst een plan, dan jouw akkoord, kleine stappen, en altijd testen.

## Werken met de Google Sheets

De Sheets zijn het geheugen van het huis: daar zie je hoe warm, vochtig of benauwd het waar was, en of een controller ergens herstart is. Je hoeft er niets voor te installeren, een browser volstaat. Ik deel ze graag met je.

**Kijken en zoeken**

1. Open “R-ROOMS Log” en ga naar het tabblad “Data”. De nieuwste rijen staan onderaan.
2. Kies in cel C1 een kamer, en kijk dan naar het tabblad “CO2-Vent”: de grafiek toont nu alleen die kamer.
3. Zoek een moment terug dat je je herinnert, bv. een feest met veel volk: je ziet de CO2 stijgen en de ventilatie harder draaien.
4. Kijk naar de kolom met de uptime: zakt die plots naar nul, dan is de controller herstart.

**Zelf een grafiek maken**

Maak een nieuw tabblad, zet in A1 een `=QUERY(...)`-formule zoals in [SCHuur: hoe ze slim werkt](https://claude.ai/artifact/N2LbdR1Zkx2U8VWciCiRHu) (bij “De logboeken in Google Sheets”), en kies Invoegen → Diagram. Probeer eens de temperatuur van twee kamers naast elkaar.

**Het script bekijken en veranderen, met hulp van AI**

Achter elke Sheet zit een klein programma, het **Apps Script**. Je vindt het via **Extensies → Apps Script**. Het is geschreven in JavaScript en ziet eruit als een Arduino-sketch: functies met een naam, en tussen `{ }` wat ze doen.

1. **Werk altijd eerst in een kopie.** Kies Bestand → Kopie maken. Het script gaat mee. Je kopie krijgt geen nieuwe gegevens van het Dashboard, maar alle oude rijen staan erin, en je kunt niets stukmaken.
2. **Vraag de AI om uitleg.** Kopieer het script naar Gemini en vraag: “Leg in eenvoudig Nederlands uit wat dit script doet.” Daarna bv.: “Ik wil een extra waarschuwingsmail als het in een kamer warmer wordt dan 26 °C. Wat moet ik veranderen?”
3. **Pas het aan in je kopie** en test het daar. Werkt het, toon het mij, dan zetten we het samen in de echte Sheet.
4. **Eén gouden regel voor de echte Sheet:** na een wijziging kies je Implementeren → Implementaties beheren → potlood → **Nieuwe versie**. Nooit “Nieuwe implementatie”: dan krijgt het script een nieuw webadres, en het Dashboard stuurt zijn gegevens nog naar het oude.

Geef de AI altijd mee waar het over gaat, bv. het stuk “Google Sheet en Apps Script” uit [TECHNIEK](https://github.com/FidelDworp/ESP32C6_ROOMS/blob/main/docs/TECHNIEK.md). Dan weet ze welke kolom wat is, en verzint ze minder.

## Hulp van AI: Gemini

Je mag elke AI gebruiken om sketches te begrijpen of aan te passen. Wat telt, is dat je de AI genoeg uitleg geeft.

- **Geef context.** Zeg welk bordje je hebt (ESP32-C6-DevKitM-1 op het Zarlar shield) en plak het adres van de repo, en vooral het **overdrachtsdocument** van die controller (`docs/<NAAM>_OVERDRACHT.md`, bv. `docs/ROOMS_OVERDRACHT.md`). Daarin staat kort hoe het in elkaar zit en wat nog openstaat.
- **Vraag eerst uitleg, dan code.** Laat Gemini uitleggen wat een stuk code doet voor je het uploadt.
- **Kleine stappen.** Vraag één ding per keer, test het, en ga dan verder.
- **Ik werk zelf met Claude.** Daarom zijn al mijn documenten zo opgebouwd dat een AI ze snel begrijpt. Dat werkt voor Gemini even goed.
- **Een AI kan zich vergissen.** Test altijd eerst op je eigen bordje, en werk nooit aan 230 V op basis van wat een AI zegt.

## Veiligheid: de gouden regels

- **Een pin van de ESP32 krijgt nooit meer dan 3,3 V.** Een sensor op 5 V kan het bordje kapotmaken. Twijfel je, meet eerst met de multimeter.
- **Dubbelcheck plus en min** voor je een voeding aansluit.
- **Werk alleen met lage spanning** (5, 10, 12 of 24 V). Aan 230 V komen we niet: dat blijft binnen gekeurde toestellen of is voor een elektricien.
- **In de SCHuur is groen-geel de min**, niet de aarding (zie Onder de motorkap). Maak zo’n draad nooit los.
- **Experimenteer niet op de controllers van de SCHuur.** Gebruik je eigen bordje. Wil je iets op een echte controller proberen, dan doen we het samen.
- **Spreek een IP-adres af** voor je eigen bordjes (bv. tussen .85 en .99), zodat ze de SCHuur niet in de weg zitten.

## Zelf iets ontwerpen

Wil je later zelf iets maken, zoals een kapje of een eigen print? Zo zou ik beginnen:

1. **Een kapje in 3D.** Begin met iets eenvoudigs, bv. een doosje voor een sensor. In **OpenSCAD** beschrijf je de vorm met getallen. Vraag Gemini om de code en pas de maten zelf aan. Laat het printen bij een 3D-printer in de buurt.
2. **Eerst op een breadboard.** Steek de schakeling eerst los in elkaar met draadjes. Pas als die werkt, teken je er een print van.
3. **Een print tekenen in EasyEDA.** Eerst het schema, dan de print. Kies de onderdelen uit de catalogus van LCSC, dan weet de fabriek meteen wat ze moet solderen.
4. **Laten maken.** Upload de bestanden naar de fabriek en kies of ze de SMD-onderdelen voor je solderen. Na een week of twee heb je de prints in de bus.
5. **Laat het nakijken.** Toon je schema aan mij of aan een AI voor je bestelt. Een fout op de print kost een nieuwe bestelling.

Als je wilt, neem ik je een keer mee door het hele proces, van schema tot print in de bus.
