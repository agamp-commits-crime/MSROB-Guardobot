# Guardobot README – Was vor der Abgabe noch ergänzt oder geprüft werden muss

Diese Liste basiert auf dem Repository `agamp-commits-crime/MSROB-Guardobot` (Branch `main`) und den zuvor hochgeladenen README-Versionen. Sie trennt Informationen, die nicht aus dem Code ableitbar sind, von überprüfbaren technischen Problemen.

## Verpflichtend für die Aufgabenstellung

- [ ] **KI-Nutzung:** ChatGPT (Museum/README) und Claude (Mapping/Johannes und Perception) sind eingetragen. Navigation/Mission und weitere Teammitglieder müssen ihre tatsächliche Nutzung noch bestätigen; eigene Codeprüfung bei ChatGPT ggf. ergänzen.
- [ ] **Backup-Video:** Link ergänzen und mit einem nicht angemeldeten Browser bzw. Testaccount auf Zugänglichkeit prüfen.
- [ ] **Eigenleistungen/Urheberschaft:** Bestätigen, welche Subsysteme selbst entwickelt wurden und welche aus Beispielen, Tutorials oder externen Repositories übernommen wurden; bei Bedarf Namen zuordnen.
- [ ] **Gesamtsystemtest:** Wurde eine vollständige Mission mit echter Kameraerkennung, Priorisierung, Navigation und Käfigbewegung erfolgreich getestet? Testdatum, Umgebung, Ergebnis und etwaige Fehler nennen.
- [ ] **Frische Installation:** Build- und Run-Befehle auf Ubuntu 24.04 mit ROS 2 Jazzy und Gazebo Harmonic testen; fehlende Systempakete dokumentieren.

## Neuer Repository-Abgleich

- [x] Mapping-Eigenleistungen, Claude-Nutzung und berichtete Tests (14.12.2026, 100 % bzw. 99,6 % offline) übernommen.
- [x] Perception-Claude-Nutzung und berichtete Fehlerursachen übernommen.
- [x] Neue Navigation-Optionen `delayed_nav2`, `start_perception`, `reset_perception`, `view_from_marker` mit Code abgeglichen.
- [ ] Verzögerten Nav2-Start und Wiederverwendung von Marker-Erkennungen praktisch testen; Mapping startet den Detector nicht automatisch.
- [ ] Navigation/Mission: Eigenleistungen, Quellen, KI-Nutzung und Testergebnisse vom zuständigen Kollegen bestätigen lassen. Im aktuellen main steht hierzu noch kein eigener neuer Dokumentationsabschnitt.

## Ergänzung zum Perception-Test

- [x] ArUco-Verfahren, Schnittstellen, Parameter, Debugging und berichtete Positionsabweichung unter 10 cm in die README aufgenommen.
- [ ] Optional zur Reproduzierbarkeit: Testdatum, Anzahl erkannter Marker, Referenzkoordinaten, Einzelabweichungen und Testbedingungen ergänzen. Der berichtete Perception-Test ersetzt keinen Gesamtsystemtest.

## Konkret im Repository aufgefallene Punkte

- [x] Veraltetes `scripts/start_museum.sh` auf `main` gelöscht; Hinweise aus der neuen README entfernt. Simulationsstart nach der Löschung noch lokal prüfen.
- [ ] In `teambot_bringup/package.xml`, `teambot_navigation/package.xml` und `teambot_perception/package.xml` stehen `TODO`-Lizenzangaben. Diese mit den echten Lizenzen abstimmen; auch Paketbeschreibungen aktualisieren.
- [ ] In `teambot_navigation/setup.py` steht `Apache-2.0`, während die `package.xml`-Lizenz `TODO` ist. Konsistent machen; nicht pauschal behaupten, das ganze Repository sei Apache-2.0.
- [ ] `teambot_perception/teambot_perception/aruco_detector.py` nutzt die API `cv2.aruco.Dictionary_get` und `DetectorParameters_create`. Kompatibilität mit der installierten OpenCV-Version prüfen; je nach Version sind Änderungen erforderlich.
- [ ] In `teambot_perception/config/exhibits.yaml` sind zwei feste Vasenpositionen eingetragen; der Weltgenerator platziert Exponate jedoch zufällig. Dummy-Perception als Testmodus erklären oder an den aktuellen Layoutgenerator anpassen.
- [ ] Der Mission Controller markiert ein Objekt nach erfolgreichem Navigationsziel als `secured`, sendet dann den Käfigbefehl, erhält aber keine Bestätigung der tatsächlichen Käfigbewegung. Dies nicht als nachgewiesene erfolgreiche Sicherung darstellen.
- [ ] Im inspizierten Mission Controller ist keine Erkennung verdächtiger Aktivitäten enthalten. Falls gefordert, ergänzen oder explizit als nicht implementiert deklarieren.
- [ ] Die alte README erwähnt obsolete Spawnkoordinaten, TurtleBot3 und eine fehlende ROS-Käfigintegration; diese Aussagen nicht in die neue README übernehmen.
- [ ] Eine eigene Projektübersicht `MUSEUM_INTERFACE.md` dokumentiert erfolgreiche Käfig-/Randomisierungstests, aber die vollständig integrierte Mission noch als ausstehend. Den aktuellen realen Teststand im Team klären.
- [ ] Exakte Creative-Commons-Lizenzvariante der beiden Sunken-Vase-Modelle überprüfen. Die frühere Angabe `CC 4.0` ist unpräzise.
- [ ] Rechte und Quellen des zusätzlichen `pallet_box_mobile`-Modells sowie der Museums-/Ständer-Assets prüfen und ggf. ergänzen.
- [ ] Die zehn Markerstände und die dynamischen fünf Ausstellungsplätze in der Demo sichtbar machen und gegebenenfalls Screenshot/GIF ergänzen (optional).

## Was ich ohne Bestätigung bewusst nicht behauptet habe

- Dass sämtliche ROS-/Python-Abhängigkeiten auf einem frischen Rechner ohne Nacharbeit installiert werden.
- Dass die komplette Mission mit realer ArUco-Erkennung nachweislich fehlerfrei durchläuft.
- Dass die Sicherheitskäfige Objekte physisch einschließen oder ihre Zielhöhe rückmelden.
- Dass der Roboter verdächtige menschliche Aktivitäten erkennt.
- Dass einzelne Teammitglieder bestimmte Dateien geschrieben haben.
- Dass weitere KI-Tools über die ausdrücklich berichtete ChatGPT- und Claude-Nutzung hinaus verwendet wurden.
- Dass ein noch unbekannter Videolink existiert.

## Abgabeempfehlung

1. README-Datei gegen den aktuellen Code abgleichen und lokal testen.
2. KI-Tabelle, Teambeiträge und Backup-Video aus tatsächlichen Projektinformationen ergänzen.
3. Die aufgelisteten technischen Widersprüche beheben, wo erforderlich.
4. README als `README.md` ins Repository übernehmen. Die GitHub-Version wurde von mir **nicht** verändert.
