# Lokalizacja źródła dźwięku na ESP32-S3

Firmware oblicza kierunek nadejścia dźwięku lokalnie. Nie wysyła próbek PCM.
Wynik na porcie szeregowym ma postać:

```text
ANGLE 123.45
```

Kąt jest podawany w zakresie `0..360` stopni. `0` oznacza prawą stronę
macierzy, a `90` stronę górnej pary mikrofonów.

## Dwa niezależne kontrolery I2S

I2S0 i I2S1 pracują jako niezależne mastery. Nie należy łączyć ich linii BCLK
ani WS/LRCLK. Każdy kontroler obsługuje jedną przekątną prostokąta, dlatego
algorytm nie musi korelować kanałów należących do różnych zegarów.

| Para | Kontroler | BCLK | WS/LRCLK | DOUT |
|---|---:|---:|---:|---:|
| top-left + bottom-right (MK1 + MK3) | I2S0 | GPIO11 | GPIO10 | GPIO12 |
| top-right + bottom-left (MK4 + MK2) | I2S1 | GPIO1 | GPIO42 | GPIO40 |

Mapowanie slotów I2S:

| Mikrofon | Kontroler | Slot | L/R / SEL |
|---|---:|---:|---:|
| top-left / MK1 | I2S0 | LEFT | GND |
| bottom-right / MK3 | I2S0 | RIGHT | 3V3 |
| top-right / MK4 | I2S1 | LEFT | GND |
| bottom-left / MK2 | I2S1 | RIGHT | 3V3 |

Nazwy narożników są logicznymi nazwami istniejącego algorytmu. Przed pomiarem
kąta trzeba dopasować je oraz wymiary macierzy do faktycznego rozmieszczenia
portów akustycznych PCB.

## Uruchomienie

```bash
pio run -t upload --upload-port /dev/ttyACM0
pio run -e esp32-s3-devkitc-1 -t upload --upload-port /dev/ttyACM0
pio device monitor -b 115200 --port /dev/ttyACM0
```

W monitorze należy wysłać na przykład:

```text
START 300
```

Komendy `STATUS` i `STOP` służą odpowiednio do sprawdzenia i zatrzymania
serwisu.

## Zapis pomiarów kąta i błędu dopasowania do TXT

Najpierw wgraj aktualny profil lokalizacji, który obsługuje polecenie
`MEASURE <sekundy>`. Zamknij Serial Monitor przed uruchomieniem skryptu:

```bash
cd ~/studia/Source_Localization_System
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -t upload
~/.platformio/penv/bin/python pc_tools/record_angles.py --seconds 60
```

Skrypt sam zatrzymuje poprzednią sesję, rozpoczyna pomiar i kończy zapis po
zadanym czasie. `--seconds` przyjmuje całkowitą liczbę sekund od 1 do 300.
Domyślny plik to `pomiary/<data_czas>.txt`. Opcjonalnie można podać
`--output pomiary/test_90.txt` i `--port /dev/ttyACM1`.
Istniejące pliki nie są nadpisywane.

Format jest tekstowy, z trzema kolumnami rozdzielonymi tabulatorami:

```text
czas_s	kat_deg	blad_dopasowania_cm
0.235617	267.30	0.0113
0.438921	267.45	0.0251
```

- `czas_s`: czas na ESP32 od rozpoczęcia sesji do zakończenia odczytu bloku
  I2S, przed obliczeniami FFT. Obejmuje uruchomienie mikrofonów i nie zależy
  od opóźnienia odczytu USB na komputerze.
- `kat_deg`: uśredniony kąt, taki sam jak w zwykłym komunikacie `ANGLE`
  i na pierścieniu LED.
- `blad_dopasowania_cm`: błąd bieżącego dopasowania geometrycznego, przed
  uśrednianiem kąta. Nie jest różnicą kątów względem rzeczywistego źródła.

Zapisywane są zaakceptowane pomiary; odrzucone fragmenty nie tworzą wierszy,
dlatego odstępy czasu mogą być nierówne. Brak zaakceptowanych wyników daje
plik z samym nagłówkiem. Ctrl+C zatrzymuje sesję i zachowuje zapisane wiersze.
Reset lub błąd transmisji przerywa pomiar z informacją o pliku częściowym.

Polecenie `START <sekundy>` nadal wypisuje zwykłe `ANGLE <kąt>`.
`MEASURE <sekundy>` włącza strumień:

```text
MEASUREMENT <czas_od_startu_us> <kat_deg> <blad_dopasowania_cm>
```

Tryb TXT działa w profilach lokalizacji i MotionScout. Profil
`esp32-s3-recorder` jest przeznaczony do próbek audio i odrzuca `MEASURE`.

Testy narzędzia (w tym komunikacja przez symulowany port szeregowy):

```bash
~/.platformio/penv/bin/python -m unittest discover -s pc_tools/tests -v
```

## Diagnostyczne nagrywanie czterech mikrofonów

Osobny profil `esp32-s3-recorder` wgrywa firmware przesyłający cztery kanały
PCM16 przy 16 kHz przez natywny USB Serial/JTAG. Służy do sprawdzania mikrofonów oraz kalibracji;
zastępuje na czas testu firmware lokalizacyjny.

```bash
~/.platformio/penv/bin/pio run -e esp32-s3-recorder -t upload
```

Odbiór i zapis czterech kanałów uruchamia się z katalogu głównego repozytorium:

```bash
~/.platformio/penv/bin/python pc_tools/record_mics.py --seconds 10
```

Skrypt sam wysyła `STOP`, następnie `START`, odbiera cztery kanały i zatrzymuje
nagrywanie. Zamknij Serial Monitor i pozostałe skrypty korzystające z portu.
W nowym katalogu `nagrania/<data_czas>/` powstają `MK1.wav`–`MK4.wav` oraz
`mikrofony.wav` z kanałami w kolejności MK1, MK2, MK3, MK4.
Skrypt sprawdza kolejność pakietów i bloków; błędy transmisji przerywają zapis.
Wspólny numer bloku nie oznacza synchronizacji próbek pomiędzy dwoma
niezależnymi zegarami I2S.

Opcje: `--port /dev/ttyACM1`, `--seconds 30`, `--output nagrania/test_1`.
Folder docelowy musi być nowy. Zależności PC: `pc_tools/requirements.txt`
(`pyserial`; dostępny także w środowisku PlatformIO).

Powrót do lokalizacji wymaga ponownego wgrania domyślnego środowiska:

```bash
pio run -e esp32-s3-devkitc-1 -t upload --upload-port /dev/ttyACM0
```

## Algorytm

Serwis analizuje bloki 512 próbek przy 48 kHz. GCC-PHAT jest wykonywany tylko
dla dwóch zsynchronizowanych przekątnych: top-left--bottom-right oraz
top-right--bottom-left. Zmierzony lag jest interpolowany podpróbkowo i
ograniczony fizyczną długością przekątnej.

Kąt jest wybierany przez ważoną minimalizację błędu pomiędzy dwoma zmierzonymi
TDOA a opóźnieniami przewidywanymi przez model fali płaskiej dla kierunków
0--360 stopni. Pomiary z dużym residuum są odrzucane, a pięć ostatnich
zaakceptowanych kierunków jest uśrednianych kołowo. Porty akustyczne na PCB
tworzą kwadrat o boku 0,090 m: szerokość i wysokość wynoszą po 90 mm,
a przekątna około 127,3 mm. Wymiary są ustawione w `src/main.cpp`.
Próg błędu dopasowania wynosi 0,03 m (3 cm).
