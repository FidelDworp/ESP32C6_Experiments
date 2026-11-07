# Overdracht — Experimenten (ESP32C6_Experiments)

*Stand 7 november 2026 — Filip Delannoy (FiDel), Zarlardinge (BE)*

Dit document start een nieuw gesprek met Claude over losse test- en proefsketches voor de ESP32-C6. **Hier horen experimenten thuis, niet in de productiesketches** (spelregel uit de ROOM-standaard).

**Werkwijze en afspraken:** zie de [overkoepelende overdracht](https://github.com/FidelDworp/Zarlardinge-Home-Automation/blob/main/docs/ZARLAR_OVERDRACHT.md). Kort: Nederlands · nooit een sketch of script zonder GO · eerst een plan, één stap per versie (versiekop + changelog) en daarna een 48 u-test · alles via OTA · `/json`-keys en bedieningsadressen niet wijzigen zonder akkoord · README en deze overdracht mee bijwerken · na GO compileert Claude en zet de `.bin` in `bin/`.

---

## 1. Wat en waar

Elke sketch staat in een eigen map met dezelfde naam (rechtstreeks te openen in de Arduino IDE). Overzicht: [`README.md`](../README.md).

| Map | Wat |
|---|---|
| `ESP32C6_TEST/` | pintest op een breakoutbord met ledjes, WiFi-scan, flashinfo |
| `ESP32-C6_PIN_SELFTEST/` | batchtest van alle GPIO's |
| `ESP32_WIFI-Test/` | eenvoudige WiFi-test |
| `ESP32_DS18B20_TEST/`, `ESP32C6_DS18B20_ID-scanner/` | DS18B20 uitlezen, adressen tonen |
| `Pixel_sequence_Test/` | pixelvolgorde van een serpentine-matrix |
| `docs/ESP32-C6_ping-optimalisatie.md` | notities over ping en WiFi |
| `old/` | Matter-simulaties en Matter-stappenplan (niet meer in gebruik) |

## 2. Afspraken

- Testsketches hoeven geen `.bin` in `bin/` en geen 48 u-test.
- Een proef die goed blijkt, gaat pas na een aanpassing van de betrokken standaard (bv. ROOM-standaard) naar een productiesketch.
