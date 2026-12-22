# Matter-Firmware für die TyNet RS485 Bridge (Hörmann Serie 4)

**Ziel:** Eigene, minimale Firmware für das TyNet-ESP32-S3-Board im Hörmann-Antrieb (Serie 4). Garagentor und Antriebslicht sind direkt per Matter über WLAN steuerbar, ohne Home Assistant, MQTT oder Bridge. Updates kommen signiert übers WLAN, das Board bleibt im Motor.
**Design:** keine UI

## Akzeptanzkriterien
- Given frisch per USB geflashtes Board When es im Antrieb startet Then ist es per Matter-Code (QR/Pairing-Code im seriellen Log) mit Google Home, Apple Home und dem eigenen Go-Controller koppelbar; WLAN-Zugang kommt beim Koppeln per Bluetooth.
- Given gekoppeltes Tor When „Öffnen“ / „Schließen“ / „Stopp“ per Matter Then fährt der Antrieb entsprechend.
- Given Zielposition X % per Matter When der Antrieb sie anfährt Then hält das Tor bei ca. X % (per Stopp beim Erreichen, einige % Toleranz); X ≤ 5 % bzw. ≥ 95 % fährt ganz zu bzw. ganz auf.
- Given das Tor fährt oder wird per Handsender/Taster bewegt When sich der Zustand ändert Then zeigt Matter innerhalb von ~1 s Position in % und Bewegungsrichtung (öffnet/schließt/steht).
- Given gekoppeltes Board When das Antriebslicht per Matter geschaltet wird Then geht es an/aus; wird es am Antrieb geschaltet, zeigt Matter den neuen Zustand.
- Given ein mit dem eigenen Schlüssel signiertes Image When es per HTTP-Upload ans Board geschickt wird Then installiert es das Update und startet neu.
- Given ein unsigniertes oder fremd signiertes Image When es hochgeladen wird Then lehnt das Board es ab und läuft mit der bisherigen Firmware weiter.
- Given das TyNet-Board am Mac per USB-C, Test-Build und Antriebssimulator When Tor und Licht per Matter vom Go-Controller bedient werden oder im Simulator „Handsender“ gedrückt wird Then reagiert der simulierte Antrieb wie ein echter, und Matter zeigt dessen Zustand. Alle Kriterien oben lassen sich so ohne Motor prüfen; am Motor bleibt nur die Abnahme.
- Given ein Update, nach dem WLAN, Matter oder RS485-Bus nicht innerhalb von 5 Minuten laufen When diese Zeit abläuft Then startet das Board die vorherige Firmware (Rollback), Kopplung bleibt erhalten.

## Grundsatzentscheidungen
- esp-matter / ESP-IDF, Matter über WLAN - offizielles SDK, S3 hat kein Thread.
- Eigene Firmware ersetzt ESPHome, kein matterbridge/MQTT - weniger bewegliche Teile.
- Antrieb Serie 4 (UAP1-HCP-Emulation) - Protokoll-Logik `hoermann.cpp/.h` aus 14yannick/esphome-hcpbridge (MIT, mit Lizenzhinweis) übernommen; Arduino-Teile (UART, Zeit, Modbus) durch ESP-IDF ersetzt. Der ESPHome-/Home-Assistant-Teil entfällt.
- Matter-Gerätetyp Window Covering (Lift, Position %) - überall unterstützt; Darstellung als Rollladen wird hingenommen.
- Zusätzlich Antriebslicht als On/Off-Licht; keine Lüftungs-/Halböffnungs-Schalter.
- Testen ohne Motor: Host-Unit-Tests (Protokoll, Torlogik, Signaturprüfung) plus ein Python-Antriebssimulator im Repo (Modbus-Master über pymodbus), der mit dem TyNet-Board spricht. Kein USB-RS485-Adapter, kein Nachbau als Mac-Variante.
- OTA herstellerspezifisch: Push per HTTP-Upload, Image-Signatur gegen eingebauten Schlüssel geprüft; kein Matter-OTA (Test-VID nicht im DCL, Controller kein OTA Provider).

## Annahmen
- Test-VID/PID (0xFFF1/0x8000) und Test-DAC aus esp-matter; für Google wird die Test-VID/PID in der Developer Console angelegt (manuell, durch dich).
- Erstes Flashen einmalig per USB-C; danach nur noch OTA.
- Flash wird vor dem ersten Flashen per `esptool.py flash_id` geprüft. Die TyNet-Images nennen mal 4 MB, mal 8 MB. Bei 4 MB wird es mit zwei OTA-Slots à ~1,9 MB eng, ist aber machbar (Größenoptimierung).
- RS485 an GPIO17 (TX) und GPIO18 (RX), 57600 8E1, Modbus-Slave 2. Die Senderichtung schaltet das Board selbst.
- Upload-Endpunkt nur im LAN erreichbar, ohne zusätzliches Passwort; die Signatur ist die Absicherung. Downgrade auf ältere signierte Versionen bleibt möglich.
- Werksreset (Kopplungen und WLAN löschen): BOOT-Taste 10 s halten. Wird die letzte Kopplung per Matter entfernt, öffnet sich das Kopplungsfenster ebenfalls neu.
- Der Test-Build schickt den Busverkehr über die USB-Konsole statt über RS485. Den echten RS485/UART-Pfad prüft erst die Abnahme am Motor.
- Der Go-Controller koppelt nur über IP. WLAN bekommt das Board über eine Google-/Apple-Kopplung (danach Kopplungsfenster für den Controller öffnen) oder im Test-Build per Konsolenbefehl.
- Fällt der RS485-Bus aus, bleibt der letzte Zustand stehen; Fehler nur im Log.

## Out of Scope
- Serie 3 / ältere UAP1-Protokolle.
- Lüftungsstellung, Halböffnung, Closure-Gerätetyp (Matter 1.5).
- Matter-OTA, Zertifizierung, Produktions-DAC/VID.
- Web-Oberfläche, MQTT, Home-Assistant-API.
- Anpassungen am Go-Controller.
