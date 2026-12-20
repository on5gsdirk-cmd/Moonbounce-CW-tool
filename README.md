# Doppler847

EME-hulpprogramma voor Windows van ON5GS, voor CW-moonbounce op 1296 MHz met een transverter en een Yaesu **FT-847** of **FT-991** als IF-transceiver (144 MHz).

## Wat het doet

- **TX-Doppler:** de RX blijft vast op de skedfrequentie. Druk je op de spatiebalk, dan zet het programma de VFO op de TX-frequentie met Doppler-correctie en zet het daarna de sequencer in PTT. Na het zenden gaat de VFO terug.
  - *QSO:* je wordt op de skedfrequentie gehoord, met de Doppler van jezelf en van het tegenstation verrekend.
  - *Eigen echo:* je echo komt terug op de skedfrequentie.
- De skedfrequentie **volgt de VFO-knop** van de rig.
- **CW-skimmer:** waterval van ~2 Hz resolutie met decoders voor zwakke, trage CW, gemaakt voor fading (QSB). De snelheid kan automatisch of vast.

De FT-847 kent geen split via CAT, en SAT mode werkt niet op één band. Daarom zet het programma bij beide rigs zelf de VFO om.

## EXE maken

1. Installeer Python 3.12 (vink *Add python.exe to PATH* aan).
2. Dubbelklik op `Maak_EXE.bat`. Daarna staat `Doppler847.exe` in de map.

Je kunt ook de GitHub Actions-workflow gebruiken (Actions → *Doppler847 EXE bouwen* → artifact).

Zie `LEESMIJ.txt` voor de instellingen. **Break-in moet uit**, en test eerst met je eigen echo.
