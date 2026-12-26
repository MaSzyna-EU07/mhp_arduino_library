# Protokół sprzętowy MaSzyny v2 - biblioteka dla Arduino

Biblioteka klienta **MHPv2** (znanego też jako UART v2), czyli protokołu, którym symulator
[MaSzyna](https://github.com/MaSzyna-EU07/maszyna) rozmawia ze sprzętem zewnętrznym: pulpitami
maszynisty, panelami kontrolek, miernikami, panelami radia i kompletnymi kabinami symulatorowymi.

W przeciwieństwie do starego układu UART v1 nic nie jest tu przypisane na sztywno do przesunięcia w
bajtach. Kontroler mówi, jakie symbole go interesują, podając ich nazwy, symulator odsyła krótkie
uchwyty ważne w obrębie sesji i od tej chwili przez łącze jadą tylko te wartości, o które
poproszono.

Specyfikacja protokołu leży w repozytorium symulatora: `docs/hardware_protocol_v2_pl.txt` (polska)
oraz `docs/hardware_protocol_v2.txt` (angielska).

## Co biblioteka robi za Ciebie

* ramkowanie COBS z nagłówkiem chronionym CRC32C, więc ramka przekłamana albo odebrana w połowie zostaje odrzucona, a nie źle zinterpretowana
* całe powitanie: HELLO, WELCOME, rozwiązanie symboli, subskrypcje, snapshot początkowy, DEVICE_READY
* automatyczne wznawianie połączenia - wypnij kabel USB, wepnij z powrotem, wszystko rozwiąże się i zasubskrybuje samo
* pamięć podręczna stanu z jakością każdej wartości, więc miernik odróżni „brak danych" od „nie dotyczy tego pojazdu" i od prawdziwego zera
* komendy dyskretne z potwierdzeniem i ponawianiem, odporne na powtórne wykonanie
* nastawy ciągłe z własnymi numerami sekwencji, więc spóźniony pakiet nie cofnie nowszej pozycji
* pomoc przy wejściach: ustalenie stanu wyjściowego przełączników po połączeniu, wykrywanie zboczy, strefa nieczułości i ograniczanie częstotliwości dla wejść analogowych
* log tekstowy: linie wysłane przez kontroler trafiają do logu symulatora i do jego panelu diagnostycznego
* procedury diagnostyczne: kontroler zgłasza, co potrafi, operator uruchamia wybraną procedurę z panelu diagnostycznego, a procedura może wyświetlić w symulatorze okno komunikatu i odczytać, który przycisk został wciśnięty
* statystyki łącza odpowiadające temu, co symulator pokazuje w panelu diagnostycznym
* brak dynamicznej alokacji, brak wywołań blokujących, brak własnych timerów i przerwań

## Obsługiwane płytki

Wszystko, co ma `Stream` (sprzętowy port szeregowy) i kompilator C++11: Uno, Nano, Mega, Leonardo,
ESP32, ESP8266, RP2040, STM32, Teensy, SAMD. Na Uno biblioteka razem z niewielkim szkicem mieści się
w około 800 bajtach RAM przy dostrojonych limitach opisanych niżej; na Mega wartości domyślne są
wygodne.

## Instalacja

Skopiuj ten katalog do katalogu `libraries` Arduino albo dodaj go jako podmoduł i wskaż środowisku.
Następnie:

```cpp
#include <MHPv2.h>
```

## Strona symulatora

Dopisz do `eu07.ini` jeden wpis na każdy kontroler:

```
uart2 COM4 115200
```

Diagnostyka każdego łącza pojawia się w panelu diagnostycznym symulatora, w sekcji
**Hardware Protocol v2**.

## Szybki start

```cpp
#include <MHPv2.h>

MHPClient mhp(Serial1);

uint8_t stVelocity, cmdBrake, cmdHorn;

void setup()
{
    Serial1.begin(115200);

    stVelocity = mhp.subscribeState("state.velocity", MHP_PERIODIC_OR_CHANGE, 50, 0.2f);
    cmdBrake   = mhp.addCommand("command.trainbrakeset");
    cmdHorn    = mhp.addCommand("command.horn");

    mhp.begin("EU07 Main Desk", "cab.main");
}

void loop()
{
    mhp.poll();

    if (mhp.ready()) {
        mhp.control(cmdBrake, mhpScale(analogRead(A0), 0, 1023, 0.0f, 1.0f));
        mhp.button(cmdHorn, digitalRead(2) == LOW);
    }

    analogWrite(5, mhp.isValid(stVelocity)
        ? (int)mhpScale((long)mhp.getFloat(stVelocity), 0, 160, 0.0f, 255.0f)
        : 0);
}
```

`poll()` trzeba wołać tak często, jak się da; nigdy nie blokuje. Cała reszta jest opcjonalna.

## API

### Rejestracja symboli (przed `begin()`)

| Wywołanie | Znaczenie |
| --- | --- |
| `subscribeState(nazwa, tryb, okresMs, strefaNieczulosci)` | symbol stanu, który symulator ma nam przysyłać |
| `addState(nazwa)` | symbol stanu rozwiązany, ale niesubskrybowany |
| `addCommand(nazwa)` | symbol komendy dla `sendCommand()` i `setControl()` |

Wszystkie trzy zwracają identyfikator symbolu albo `MHP_INVALID_SYMBOL`, gdy tablica jest pełna.
Nazwy muszą pozostać ważne przez cały czas działania programu - normalnym przypadkiem są literały
napisowe.

Tryby subskrypcji: `MHP_PERIODIC`, `MHP_ON_CHANGE`, `MHP_PERIODIC_OR_CHANGE`. Strefa nieczułości
jest bezwzględna i wyrażona w jednostce symbolu, więc `0.01f` przy `state.pipe_pressure` oznacza
„powiadom mnie o zmianach od 0,01 bara wzwyż".

### Odczyt stanu

| Wywołanie | Znaczenie |
| --- | --- |
| `getFloat(sym)` / `getLong(sym)` / `getBool(sym)` | ostatnio odebrana wartość |
| `quality(sym)` | `MHP_QUALITY_VALID`, `STALE`, `UNAVAILABLE`, `INVALID`, `NOT_APPLICABLE` |
| `isValid(sym)` | jakość to VALID |
| `isApplicable(sym)` | symbol coś znaczy w bieżącym pojeździe |
| `value(sym)` | całe `MHPValue` (liczba, typ z łącza, jakość) |

Zanim wysterujesz miernik, sprawdź jakość. `state.hv_voltage` w spalinowozie przychodzi jako
`NOT_APPLICABLE`, a nie jako 0 V - zaparkuj wskazówkę, zamiast pokazywać zero.

### Sterowanie symulatorem

| Wywołanie | Znaczenie |
| --- | --- |
| `sendCommand(sym, akcja, p1, p2)` | komenda dyskretna, ponawiana aż do potwierdzenia |
| `sendCommandFast(sym, akcja, p1, p2)` | to samo bez potwierdzania |
| `setControl(sym, wartosc)` | nastawa ciągła, wysyłana natychmiast |
| `button(sym, wcisniety)` | PRESS/RELEASE tylko na zmianach, ze stanem wyjściowym po połączeniu |
| `button(symOn, symOff, stan)` | przełącznik dwupozycyjny sterujący dwiema różnymi komendami |
| `control(sym, wartosc, strefa, minOdstepMs)` | nastawa analogowa, wysyłana tylko przy realnym ruchu |

Akcje to `MHP_PRESS`, `MHP_RELEASE`, `MHP_REPEAT`.

`button()` celowo nic nie robi przy pierwszym wywołaniu po połączeniu: pozycja, w której akurat stoi
przełącznik w chwili podłączenia pulpitu, jest stanem wyjściowym, a nie zdarzeniem. To właśnie
sprawia, że syrena nie zatrąbi, gdy ktoś wepnie USB z wciśniętym przyciskiem.

Wartości spoza zakresu zadeklarowanego przez symulator są odrzucane z kodem `OUT_OF_RANGE`, a nie
przycinane, a informacja o odrzuceniu trafia do zwrotki `onError`.

### Łącze

| Wywołanie | Znaczenie |
| --- | --- |
| `connected()` / `ready()` | sesja nawiązana / wysłano DEVICE_READY |
| `linkState()` | `MHP_LINK_HELLO`, `RESOLVING`, `SUBSCRIBING`, `READY` |
| `sessionId()`, `frameSize()` | bieżąca sesja |
| `silenceMs()` | milisekundy od ostatniej poprawnej ramki |
| `statistics()` | ramki, błędy CRC i ramkowania, NACK-i, retransmisje, sesje, czas obiegu |
| `sendDiagnostics(...)` | napięcie zasilania, temperatura, przepełnienia - widoczne w panelu diagnostycznym symulatora |
| `querySymbol(sym)` | pytanie o jednostkę i zakres, odpowiedź przez `onSymbolInfo` |

Użyj `silenceMs()` jako watchdoga wyjść: około dwóch sekund bez ramki oznacza, że łącze padło, a
mierniki i lampki powinny przejść w zdefiniowany stan bezpieczny.

### Diagnostyka i log urządzenia

| Wywołanie | Znaczenie |
| --- | --- |
| `logInfo(tekst)` / `logWarning` / `logError` / `logDebug` | jedna linia do logu symulatora i do panelu diagnostycznego |
| `log(poziom, tekst, liczba)` | to samo z dopisaną liczbą, bez wciągania printf |
| `addDiagnostic(nazwa)` | rejestruje procedurę; nazwa jest tym, co operator zobaczy na rozwijanej liście |
| `onDiagnosticRun(zwrotka)` / `onDiagnosticCancel(zwrotka)` | symulator prosi o uruchomienie albo przerwanie procedury |
| `diagnosticActive()` / `diagnosticFunction()` | która procedura akurat działa |
| `diagnosticProgress(procent, komunikat)` | widoczne na żywo w panelu diagnostycznym |
| `diagnosticFinished(sukces, komunikat)` | kończy procedurę |
| `prompt(tekst, opcja0, opcja1, opcja2)` | prosi symulator o okno komunikatu; bez nazw przycisków pokazuje samo OK |
| `promptPending()` / `promptAnswered()` / `promptResult()` | czekanie na użytkownika i odczyt numeru przycisku (albo `MHP_PROMPT_DISMISSED`) |

Procedura nie może blokować: `onDiagnosticRun` tylko ją uzbraja, a praca dzieje się jako mała maszyna
stanu tykana z `loop()` — dzięki temu heartbeaty lecą dalej, kiedy użytkownik się zastanawia.
Przykład `ValveCalibration` robi dokładnie to:

```cpp
fnCalibrate = mhp.addDiagnostic("kalibruj zawory analogowe");   // w setup()

// krok 1 maszyny stanu
if (mhp.prompt("Ustaw zawor hamulca w pozycji odciecie", "Gotowe", "Przerwij")) {
    step = WAIT_RELEASED;
}
// krok 2
if (mhp.promptAnswered()) {
    if (mhp.promptResult() != 0) { mhp.diagnosticFinished(false, "przerwane"); }
    else { calibration.released = readValve(); mhp.diagnosticProgress(50, "zapisano"); step = ASK_EMERGENCY; }
}
```

Jeśli łącze padnie w trakcie procedury, biblioteka sama ją zwija: woła zwrotkę anulowania, a
symulator widzi zakończenie ze statusem FAILED.

### Zwrotki

`onState`, `onReady`, `onDisconnect`, `onError`, `onSymbolInfo`, `onContextChange`. Wszystkie są
opcjonalne; większości paneli wystarczy sama pamięć podręczna stanu. `onContextChange` odpala się,
gdy gracz zmieni pojazd - wtedy uniwersalny panel może chcieć ponownie odczytać metadane symboli.

## Pamięć i strojenie

Zdefiniuj przed dołączeniem biblioteki albo jako flagi kompilacji:

| Makro | Domyślnie | Znaczenie |
| --- | --- | --- |
| `MHP_MAX_SYMBOLS` | 16 | ile symboli można zarejestrować |
| `MHP_FRAME_SIZE` | 192 | bufor odbiorczy i nadawczy oraz rozmiar ramki ogłaszany w HELLO |
| `MHP_MAX_PENDING` | 4 | ile komend może naraz czekać na potwierdzenie |
| `MHP_MAX_DIAGNOSTICS` | 4 | ile procedur diagnostycznych może zarejestrować szkic |

Zmierzone kompilatorem avr-gcc 7.3 dla wersji 1.0 biblioteki na niewielkim, ale kompletnym szkicu (trzy symbole, nastawy i
lampki):

| Płytka | Ustawienia | Flash | RAM |
| --- | --- | --- | --- |
| Uno / Nano (atmega328p) | `-DMHP_FRAME_SIZE=96 -DMHP_MAX_SYMBOLS=8 -DMHP_MAX_DIAGNOSTICS=2` | 16,3 kB | 881 B |
| Mega (atmega2560) | domyślne | 16,5 kB | 1301 B |

Symulator negocjuje rozmiar ramki w dół, do tego, o co poprosi urządzenie, więc mały bufor kosztuje
tylko kilka dodatkowych wiadomości podczas rozwiązywania symboli.

## Uwagi o łączu

* Jedno połączenie szeregowe to jeden kontroler i jedna sesja. Każdy kontroler dostaje własny wpis `uart2`.
* 115200 bodów w zupełności wystarczy małemu panelowi; 1000000 pasuje do pełnego pulpitu z szybką płytką.
* AVR z zegarem 16 MHz (Uno, Nano, Mega, z CH340 albo 16U2 jako konwerterem USB) najlepiej działa z prędkością **250000**: jego UART dzieli ją dokładnie, a przy 115200 myli się o 2,1%.
* Rdzeń AVR buforuje tylko 64 odebrane bajty. To 5,5 ms przy 115200, 2,5 ms przy 250000 i 0,6 ms przy 1000000, więc `poll()` trzeba wołać częściej albo powiększyć bufor flagą kompilacji `-DSERIAL_RX_BUFFER_SIZE=256`. Szkic, który się spóźnia, gubi ramki, co widać w `crcErrors` i `lengthErrors` ze `statistics()`; biblioteka sobie z tym radzi, ale mierniki chodzą mniej płynnie.
* Otwarcie portu resetuje większość płytek (linia DTR), więc pulpit jest gotowy od jednej do trzech sekund po wciśnięciu **Connect** w symulatorze.
* Nastawy analogowe wysyłaj z częstotliwością 20-50 Hz, a przyciski zdarzeniowo. Wartości niezmienionych nie należy wysyłać wcale - `control()` i `button()` już o to dbają.
* W konfiguracji przechowuj **nazwy** symboli, nigdy uchwytów. Uchwyty żyją tylko tak długo jak sesja.

## Przykłady

| Szkic | Co pokazuje |
| --- | --- |
| `MinimalDesk` | najmniejszy sensowny kontroler: jedna dźwignia, jeden przycisk, jedna lampka |
| `IndicatorPanel` | panel tylko odbiorczy z miernikami PWM, obsługą jakości i watchdogiem wyjść |
| `DrivingDesk` | pełny pulpit: nastawnik, hamulce, nawrotnik, przełączniki, lampki, diagnostyka urządzenia |
| `AlerterButton` | panel bezpieczeństwa: odfiltrowany przycisk czuwaka, lampki czuwaka i SHP, buzzer |
| `ValveCalibration` | procedury diagnostyczne: kalibracja zaworu hamulca z oknami komunikatów i zapisem do EEPROM oraz test lampek |
| `LinkDiagnostics` | wypisuje stan łącza, liczniki i czas obiegu na port USB |

## Licencja

Mozilla Public License 2.0, tak jak symulator.
