<p align="center">
  <img src="docs/media/logo.png" alt="Ultimate Third Person Project" width="820">
</p>

<p align="center"><b>Płynność. Responsywność. Immersja.</b><br>
Lokomocja oparta na Motion Matching, naturalne obroty ciała oraz precyzyjne celowanie i walka w trzeciej osobie w Cyberpunk 2077.</p>

<p align="center">
  <img src="https://img.shields.io/badge/Cyberpunk_2077-2.50_%7C_2.51-FCEE0A?style=for-the-badge&labelColor=1a1a1a" alt="Cyberpunk 2077 2.50 and 2.51">
  <img src="https://img.shields.io/badge/Phantom_Liberty-required-FF2A6D?style=for-the-badge&labelColor=1a1a1a" alt="Wymagane Phantom Liberty">
  <img src="https://img.shields.io/badge/version-0.2.5_%7C_0.2.51-00E5FF?style=for-the-badge&labelColor=1a1a1a" alt="Wersja 0.2.5 i 0.2.51">
</p>
<p align="center">
  <img src="https://img.shields.io/badge/RED4ext-1.31.1_%7C_1.32.0-FCEE0A?style=flat-square&labelColor=1a1a1a" alt="RED4ext 1.31.1 | 1.32.0">
  <img src="https://img.shields.io/badge/redscript-0.5.32-00E5FF?style=flat-square&labelColor=1a1a1a" alt="redscript 0.5.32">
  <img src="https://img.shields.io/badge/CET-1.38.1_%7C_1.39.2-FF2A6D?style=flat-square&labelColor=1a1a1a" alt="CET 1.38.1 | 1.39.2">
  <img src="https://img.shields.io/badge/Codeware-1.21.4_%7C_1.22.1-FCEE0A?style=flat-square&labelColor=1a1a1a" alt="Codeware 1.21.4 | 1.22.1">
  <img src="https://img.shields.io/badge/ArchiveXL-1.28.8_%7C_1.29.1-00E5FF?style=flat-square&labelColor=1a1a1a" alt="ArchiveXL 1.28.8 | 1.29.1">
  <img src="https://img.shields.io/badge/Input_Loader-required-FF2A6D?style=flat-square&labelColor=1a1a1a" alt="Input Loader">
</p>

<p align="center">
  <b>Polski</b> · <a href="README.md">English</a> ·
  <a href="#szybki-start">Szybki start</a> ·
  <a href="#co-nowego-w-025">Co nowego</a> ·
  <a href="#zobacz-różnicę">Zobacz różnicę</a> ·
  <a href="#funkcje">Funkcje</a> ·
  <a href="#wymagania">Wymagania</a> ·
  <a href="#jak-zgłosić-problem">Zgłoś problem</a> ·
  <a href="CHANGELOG.md">Lista zmian</a> ·
  <a href="#dla-programistów">Dla programistów</a>
</p>

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

## Szybki start

> [!NOTE]
> **Wybierz paczkę do swojej wersji gry:** UTPP **0.2.5** jest do Cyberpunk 2077 **2.50**, a UTPP **0.2.51** do Cyberpunk 2077 **2.51**. Obie mają te same funkcje i te same ustawienia.
>
> Wersja 0.2.5 rozwija ruch z 0.2.0. Dodaje mądrzejsze przeskoki i wspinaczki, które nie przenikają już przez przeszkody, ślizg po masce, kamerę przyczepioną do V, losowe animacje postoju, stabilniejsze kolana i zatrzymania, brak T-pose po wczytaniu zapisu, szybsze prostowanie po zakrętach oraz ragdoll po potrąceniu przez pojazd. To nadal wczesna wersja; zobacz [listę zmian](CHANGELOG.md) i [znane problemy](#znane-problemy-w-025): garda oraz ciosy pięściami i ostrzami będą przebudowane w przyszłej wersji. Uwagi są bardzo mile widziane.

1. Zainstaluj [wymagane komponenty](#wymagania) do swojej wersji gry: RED4ext, redscript, Cyber Engine Tweaks, Codeware, ArchiveXL i Input Loader.
2. Zainstaluj paczkę UTPP do swojej wersji gry przez Vortex (**Mod manager download**) albo rozpakuj archiwum do folderu gry.
3. Uruchom grę i wczytaj zapis. V jest teraz widoczna w trzeciej osobie.
4. Opcjonalnie dostosuj mod w **Mod Settings > Ultimate Third Person**.

## Co nowego w 0.2.5

Wersja 0.2.51 to ta sama wersja moda do gry 2.51; wszystko poniżej dotyczy obu.

Bazy Motion Matching są takie same jak w 0.2.0, z dodanymi animacjami postoju. Wersja 0.2.5 zmienia głównie sposób, w jaki V radzi sobie z przeszkodami, nogami, kamerą i wczytywaniem, oraz dodaje ragdoll po potrąceniu. Pełną listę zawiera [lista zmian](CHANGELOG.md).

- **Przeskoki i wspinaczki:** V przeskakuje i wspina się z nieco większej odległości (skok wciśnięty tuż za wcześnie czeka do 0,4 s), przeskakuje niską przeszkodę w przepaść i wspina się tuż po skoku tymi samymi animacjami co z ziemi. Jeśli wybrana animacja nie pasuje do przeszkody, wypróbowywane są inne, zanim zagra animacja gry. Animacje przeskoku i wspinaczki odtwarzają się do końca, dłoń podporowa spoczywa na krawędzi przeszkody, nogi i ciało V nie wchodzą w przeszkodę, a V zachowuje kierunek, w którym biegła, i szybko wraca do tempa biegu.
- **Koniec z przenikaniem przez przeszkody:** gdy nie pasuje żaden płynny przeskok ani ślizg (np. blok zbyt głęboki do przeskoku), V wspina się na przeszkodę zamiast przez nią przechodzić. Niskie bloki, które gra uznaje za szerokie (np. przy biegu pod kątem), dostają przeskok z nogami prosto nad blokiem.
- **Ślizg po masce:** przy zaparkowanym aucie mod wybiera między własnym ślizgiem po masce (nogi w stronę przodu auta z dowolnej strony), przeskokiem a wejściem na auto. Na razie ślizg jest wykonany dla V z kobiecym ciałem w sprincie z pustymi rękami lub pięściami; w pozostałych przypadkach zostaje ślizg gry.
- **Kamera:** domyślnie jest przyczepiona do V, co ma zakończyć szarpanie V względem kamery przy długich klatkach. Unosi się też nad przeszkodą podczas przeskoku, przy ścianach i filarach najpierw przesuwa się z ramienia ku środkowi, zanim się przybliży, a stałe 4-stopniowe obrócenie rysowanego ciała zniknęło.
- **Skoki i lądowania:** animacje skoku i lądowania zmieniają się rzadziej. Muśnięcie krawędzi nie odtwarza lądowania, spadek nie uruchamia nowej animacji skoku, a każde lądowanie odtwarza się raz.
- **Zakręty:** gdy przestaniesz obracać myszą lub drążkiem podczas biegu, V od razu kończy zakręt i biegnie prosto.
- **Animacje postoju:** po 3 sekundach stania lub kucania w miejscu V odtwarza krótką, losową animację postoju, np. przenosi ciężar ciała albo rozgląda się. Domyślnie **Neutral**; **Relaxed** to bardziej rozluźniona poza z własnym zestawem. Domyślnie odtwarzają się także z wyjętą bronią; można ograniczyć je do pustych rąk albo kazać V najpierw schować broń.
- **Kolana, zatrzymania i starty:** kolana zostają nad postawionymi stopami, zabezpieczenie nie pozwala im ostro skręcać, animacja zatrzymania jest dobierana tak, by zaczynała się na postawionej stopie, a V rusza do biegu z gardy bez dodatkowych kroków. Gdy V na stojąco wyjmuje, unosi, celuje, opuszcza lub chowa broń palną, jej stopy zostają na miejscu, a długości kości jej ciała są zachowane, gdy animacja gry rozciąga stawy.
- **Wczytanie zapisu:** V stoi w rozluźnionej pozie, dopóki gra nie zacznie jej poruszać, zamiast pokazywać czasem T-pose, a jej poza płynnie trwa, gdy gra tuż po wczytaniu dodaje części do jej ciała.
- **Pięści i garda:** bez wroga w odległości około 3 m V uderza we własnym kierunku zamiast obracać się do kamery, w gardzie nogi przyjmują postawę bojową, a garda unosi się wolniej. Te animacje nie są ostateczne; zobacz znane problemy.
- **Ragdoll po potrąceniu przez pojazd** (domyślnie włączony): gdy samochód lub motocykl potrąci V, zostaje ona odrzucona jako ragdoll fizyczny i wstaje z animacją UTPP. Wymaga dodatkowych plików i podmienia pliki szkieletu gracza z gry; **jeśli używasz innych modów ze szkieletem, przeczytaj uwagi w sekcji [Zgodność z innymi modami](#zgodność-z-innymi-modami).**
- **Kontrola plików:** UTPP sprawdza raz, czy jego pliki do siebie pasują. Jeśli nie (np. po częściowej aktualizacji), komunikat prosi o ponowną instalację całego moda.
- **Menu:** „Restore defaults” w Mod Settings przywraca teraz także opcje, których wartość domyślna jest ujemna, np. wysokość kamery.

- **Celowanie przez lunetę:** V domyślnie zostaje w trzeciej osobie, także z karabinami snajperskimi i precyzyjnymi. Obraz wewnątrz lunety nie jest w trzeciej osobie rysowany; aby patrzeć przez lunetę, ustaw **Perspective while aiming with a scope** na First person.
- **Przełączanie perspektywy:** zmiana między pierwszą a trzecią osobą jest domyślnie natychmiastowa.
- **Wyłączona widoczność ciała:** animacje ruchu i walki wręcz w trzeciej osobie działają teraz także przy wyłączonej opcji **Use UTPP body visibility**.
- **Wersje gry:** mod odnajduje swoje miejsca w grze po ich zawartości. W nieznanej mu wersji gry to, czego nie znajdzie, zostaje wyłączone, a gra uruchamia się i działa bez tego. Skrypty moda są teraz w `red4ext/plugins/UTPP/scripts` i ładują się tylko razem z pluginem.

### Nowe i zmienione ustawienia

W **Mod Settings > Ultimate Third Person**:

- **Vehicles > Ragdoll when hit by a vehicle** — nowa, domyślnie włączona.
- **Camera > Quick straighten after turns**, **Steadier jump and landing animations**, **Keep leg stance when drawing a gun**, **Keep V's body proportions**, **Keep V posed while loading**, **Knees over planted feet** i **Keep V's knees natural** — nowe, wszystkie domyślnie włączone.
- **Camera > Idle animations** — nowa: Neutral (domyślnie), Relaxed albo Off. **Idle animations with a weapon**: Also with a weapon drawn (domyślnie), Only with empty hands albo Put the weapon away first.
- **Camera > Camera rise over obstacles (m)** — nowa; domyślnie 0,6, 0 wyłącza. **Camera moves toward the centre near walls** — nowa, domyślnie włączona.
- **Interactions** (opcje zaawansowane) — nowe, wszystkie domyślnie włączone: **Climbing straight after a jump**, **Try other climb animations**, **Vault and climb from farther away**, **Vault into a drop**, **Finish vault and climb animations**, **Hands and body stay on obstacles**, **Vault low blocks the game measures as wide**, **Finish the vault before a drop**, **Keep facing direction during vaults**, **Keep running pace after climbs**, **Climb instead of passing through** i **Hood slide by UTPP**. **Vault slide side**: Auto (domyślnie) albo Game.
- **Combat > Melee guard stance** i **Fists: punch in your own direction** — nowe, domyślnie włączone.
- **Perspective while aiming with a scope** — teraz domyślnie Third person (było First person). **Animated transitions** — teraz domyślnie wyłączone (było włączone).

Ustawienia „body yaw offset” i opcja kompensacji obrotu ciała na kamerze zostały usunięte; kompensacja jest zawsze włączona.

Niektóre wartości domyślne zmieniają się jednorazowo przy aktualizacji z 0.2.0; zobacz [Aktualizacja do 0.2.5](#instalacja). Pozostałe ustawienia zostają zachowane.

## Zobacz różnicę

Po lewej: oryginalne animacje gry. Po prawej: Ultimate Third Person Project. Nagrania w rzeczywistym tempie, wykonane na wcześniejszej wersji moda.

| Bieg, ślizg, kucanie | Celowanie i strzelanie | Pięści |
|:---:|:---:|:---:|
| <img src="docs/media/movement.gif" width="280"> | <img src="docs/media/aiming.gif" width="280"> | <img src="docs/media/fists.gif" width="280"> |

## Funkcje

| | | |
|:---|:---|:---|
| 🏃 **Motion Matching**<br>Animacje ruchu dobierane klatka po klatce z dużej bazy. | 🔄 **Obroty ciała**<br>V naturalnie obraca się wraz z kamerą i kierunkiem ruchu. | 🦶 **Stawianie stóp**<br>Blokowanie stóp oraz opcje stabilnych stóp, dopasowania kroku i nierównego terenu. |
| 🎯 **Celowanie**<br>Najbardziej responsywne celowanie i strzelanie w trzeciej osobie w grze. | 🔫 **Odrzut i chwyt broni**<br>Odrzut z animacji broni w grze, lewa dłoń na łożu, kolba przy ramieniu. | 🥊 **Walka wręcz**<br>Pięści, noże, katany, broń obuchowa, pałki, Ostrza Modliszkowe i Ręce Goryla w trzeciej osobie, oparte na oryginalnych animacjach walki z gry. |
| 🚗 **Pojazdy**<br>Wsiadanie do samochodów i na motocykle oraz wysiadanie w trzeciej osobie, a także ragdoll po potrąceniu. | ↔️ **Zmiana ramienia kamery**<br>Jeden klawisz na klawiaturze i padzie, przypisywany w Mod Settings. | 🎞️ **Pakiet animacji**<br>Animacje UTPP lub oryginalne animacje gry, przełączane w menu. |
| 🩻 **Poprawki deformacji**<br>Skóra ciała przeliczana dla póz moda oraz dodatkowe korekty ramion i przedramion. | ✨ **Płynne przejścia**<br>Mniej nagłych przeskoków między animacjami. | 🧾 **Logi diagnostyczne**<br>Wbudowane logi i plik raportu ułatwiają zgłaszanie problemów. |

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

### Obecne funkcje (prace w toku)

- Lokomocja oparta na Motion Matching
- Płynne przejścia między sprintem, zatrzymaniem, obrotem i kucaniem
- Obroty ciała podczas ruchu
- Koordynacja kierunku kamery i ruchu
- Blokowanie stóp ograniczające widoczne ślizganie, z opcjami stabilnych postawionych stóp i stabilnej stopy obrotu przy zwrotach i zatrzymaniach
- Dopasowanie kroku: kroki skracane do prędkości w chodzie, biegu i ruchu w kucki (opcja w menu)
- Stopy stawiane na zboczach, stopniach, schodach i krawężnikach (opcja w menu); dopasowanie kroków do schodów trzeba włączyć
- Animacje ruchu odtwarzane na ziemi w rzeczywistym tempie V
- Losowe animacje postoju, gdy V stoi lub kuca w miejscu (Neutral albo Relaxed, wyłączane w menu)
- Przeskoki i wspinaczki z większej odległości, w przepaść i po skoku, z dłonią i ciałem trzymanymi na przeszkodzie; V wspina się zamiast przenikać przez przeszkodę; ślizg po masce zaparkowanych aut (na razie V z kobiecym ciałem)
- Kamera przyczepiona do V, unosząca się nad przeszkodami i przesuwająca się ku środkowi przy ścianach
- Kolana trzymane nad postawionymi stopami, zabezpieczenie nóg i rozluźniona poza zamiast T-pose po wczytaniu zapisu
- Głowa podąża za kamerą w trybie Shooter i przy ruchu bokiem bez celowania
- Regulowane pochylenie ciała i głowy w zakrętach
- Najbardziej responsywne celowanie i strzelanie w trzeciej osobie, jakie dotąd powstało dla Cyberpunk 2077
- Ulepszony odrzut i mieszanie animacji górnej części ciała
- Lepsza ciągłość ułożenia dłoni, broni i przeładowania, w tym chwyt łoża lewą dłonią i kolba przy ramieniu
- Walka wręcz w trzeciej osobie oparta na oryginalnych animacjach gry: pięści, noże, katany, jednoręczna i dwuręczna broń obuchowa, pałki, Ostrza Modliszkowe i Ręce Goryla
- Pozycja gardy między ciosami, ciosy poruszające całym ciałem podczas stania i pozy walki wręcz w kucki
- Pięści: podczas uderzenia V obraca się w stronę przeciwnika śledzonego przez grę
- Walka dwiema broniami (pierwsza wersja): pozy, celowanie i odrzut w trzeciej osobie dla dwóch broni jednoręcznych
- Uniki na ziemi z własnymi animacjami, w kierunku wskazanym przez gracza
- Wsiadanie do samochodów i na motocykle oraz wysiadanie w trzeciej osobie
- Ragdoll po potrąceniu V przez samochód lub motocykl, a potem animacja wstawania (przełącznik w Mod Settings)
- Kontrola, czy pliki moda do siebie pasują, z komunikatem o ponownej instalacji, gdy nie pasują
- Klawisz zmiany ramienia kamery (klawiatura i pad, przypisywany w Mod Settings)
- Ruch głowy: V obraca głowę i oczy w kierunku, w którym patrzy kamera, podczas stania lub chodzenia
- Skóra obu wariantów ciała V przeliczana pod pozy moda, aby ograniczyć deformacje
- Bardziej kobieca sylwetka V z kobiecym ciałem, gdy nie trzyma broni: opadające, cofnięte barki i ręce bliżej ciała (można wyłączyć)
- Cień V podąża za ciałem w trzeciej osobie, także przy cieniach ray tracing
- Ukierunkowane korekty deformacji ramion i przedramion
- Ograniczone nagłe przeskoki między animacjami
- Wybór animacji: animacje UTPP albo oryginalne animacje gry z zachowaniem kamery w trzeciej osobie i widocznego ciała
- Wbudowane logi diagnostyczne ułatwiające zgłaszanie problemów

UTPP łączy lokomocję w trzeciej osobie, Motion Matching, obroty ciała, koordynację kamery, celowanie, odrzut, obsługę broni i przejścia animacji w jeden powiązany system.

**Celem UTPP jest stworzenie możliwie najbardziej kompletnego doświadczenia trzecioosobowego w Cyberpunk 2077,** w którym ruch, animacje, kamera i walka współpracują naturalnie.

Docelowo projekt ma obsługiwać pełne animacje fabularne, lokomocję Motion Matching i wszystkie główne systemy walki, w tym broń palną, walkę wręcz, ostrza, pięści, cyberwszczepy oraz pozostałe interakcje bojowe.

Celem nie jest jedynie pokazanie walki zza pleców V, lecz sprawienie, by każdy system walki był odpowiednio zaprojektowany pod perspektywę trzecioosobową.

**UTPP jest nadal aktywnie rozwijany.** Wiele póz, broni, stanów ciała i przejść wymaga dalszego dopracowania, ale fundament już działa i jest stale ulepszany.

**Jeśli chcesz pomóc w rozwoju Ultimate Third Person Project dla Cyberpunk 2077, pobierz UTPP, sprawdź go w swojej konfiguracji i podziel się uwagami.**

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

## Pakiet animacji

Wybierz animacje w **Mod Settings > Ultimate Third Person > General > Animation pack**.

- **Ultimate Third Person Project** (domyślnie) — animacje tego moda dla ruchu, celowania, przeładowania, walki wręcz i pojazdów.
- **Game Animations** — oryginalne animacje gry na ciele widocznym w trzeciej osobie. Kamera trzecioosobowa, całe ciało, głowa, celownik i klawisz zmiany ramienia pozostają aktywne. Ruch moda, pozy broni, odrzut, chwyt dłoni, korekty barków i pochylenia, pokonywanie przeszkód, autorskie przeładowanie, animacje walki wręcz, wsiadania i wysiadania oraz tryb Shooter zostają wyłączone, a zależne od nich opcje nie mają działania. V obraca się wraz z kamerą, tak jak w grze.

Zmiana działa od razu, gdy V stoi bezczynnie. Animacje walki wręcz, pojazdów i przeładowania zmieniają się przy następnym wyjęciu broni, wejściu do pojazdu lub przeładowaniu. Gdy V przeładowuje, celuje, walczy, wspina się, prowadzi pojazd lub uczestniczy w scenie, zmiana czeka do zakończenia tej czynności. Pozostałe ustawienia są zachowane i wracają po ponownym wybraniu animacji UTPP. Archiwa moda pozostają zainstalowane i nadal zastępują część zasobów gry także z tym pakietem; ich wpisy UTPP są wtedy nieaktywne.

Oryginalne animacje gry powstały dla ciała pierwszoosobowego, dlatego przy Game Animations mogą wrócić deformacje ramion i barków — to właśnie je korygują animacje UTPP.

## Wymagania

Poniższe wymagania są potrzebne do poprawnego działania UTPP.

**Wymagana wersja gry**

- **Cyberpunk 2077 w wersji 2.50** z UTPP **0.2.5** albo **w wersji 2.51** z UTPP **0.2.51**
- **Dodatek Phantom Liberty**

> [!IMPORTANT]
> Steam, GOG i Epic aktualizują grę do najnowszej wersji. Numer wersji widać w menu głównym gry. Wersje gry starsze niż 2.50 nie są obsługiwane.

**Wymagane frameworki i mody pomocnicze**

| Framework | Gra 2.50 (UTPP 0.2.5) | Gra 2.51 (UTPP 0.2.51) | Do czego służy w UTPP |
|---|---|---|---|
| **RED4ext** | 1.31.1 | 1.32.0 | ładuje główny plugin UTPP |
| **redscript** | 0.5.32 | 0.5.32 | skrypty UTPP |
| **Cyber Engine Tweaks** | 1.38.1 | 1.39.2 | logika ustawień, kamery, ciała i pojazdów |
| **Codeware** | 1.21.4 | 1.22.1 | rozszerzenia API dla skryptów UTPP |
| **ArchiveXL** | 1.28.8 | 1.29.1 | dodatkowe animacje i archiwa |
| **Input Loader** | 0.2.6 | 0.2.7 | klawisz zmiany ramienia kamery; pozostałe funkcje działają bez niego |
| **Mod Settings** (zalecany) | 0.2.30 | 0.2.39 | strona Ultimate Third Person w ustawieniach gry |

> [!WARNING]
> Użyj kolumny swojej wersji gry: każde wydanie frameworka jest przygotowane dla jednej wersji gry, a RED4ext i Cyber Engine Tweaks do 2.50 nie działają z 2.51. Nowsze wersje przeznaczone do Twojej wersji gry mogą działać, ale ich zgodność nie jest gwarantowana do czasu sprawdzenia.

Zainstaluj i zaktualizuj wymagane frameworki przed zgłoszeniem problemu z UTPP.

Nie używaj przestarzałych, zdublowanych ani wymieszanych wersji wymaganych frameworków. Jeśli gra nie uruchamia się lub UTPP nie zostaje załadowany, najpierw sprawdź poprawność instalacji zależności i ich zgodność z wersją gry.

## Instalacja

<details>
<summary><b>Instalacja przez Vortex</b></summary>

1. Otwórz sekcję Files na [stronie UTPP w Nexus Mods](https://www.nexusmods.com/cyberpunk2077/mods/35614).
2. Kliknij **Mod manager download**.
3. Zainstaluj i włącz UTPP w Vortex.
4. Wdróż mody, jeśli Vortex o to poprosi.
5. Uruchom Cyberpunk 2077 i wczytaj zapis.
6. Miłej zabawy!

</details>

<details>
<summary><b>Instalacja ręczna</b></summary>

1. Otwórz sekcję Files na [stronie UTPP w Nexus Mods](https://www.nexusmods.com/cyberpunk2077/mods/35614).
2. Kliknij **Manual download**.
3. Otwórz pobrane archiwum.
4. Wypakuj zawartość pobranego folderu do katalogu gry Cyberpunk 2077.
5. Zachowaj strukturę folderów z archiwum.
6. Uruchom Cyberpunk 2077 i wczytaj zapis.
7. Miłej zabawy!

</details>

> [!CAUTION]
> Przy aktualizacji UTPP usuwaj stare pliki wyłącznie wtedy, gdy nakazuje to opis wydania. Nie mieszaj plików z różnych wersji UTPP.

**Aktualizacja do 0.2.5 lub 0.2.51:** zainstaluj paczkę do swojej wersji gry na posiadaną wersję i pozwól zastąpić wszystkie pliki. Nie trzeba usuwać żadnego pliku ze starszej wersji. Nie mieszaj plików z różnych wersji UTPP; jeśli pliki do siebie nie pasują, komunikat na ekranie poprosi o ponowną instalację całego moda. Twoje ustawienia nie są resetowane. Przy przejściu z 0.2.0 część wartości domyślnych zmienia się jednorazowo przy pierwszym uruchomieniu: włączane są **Melee guard stance** i **Ragdoll when hit by a vehicle**, kamera zostaje przyczepiona do V (opcja deweloperska „Camera as a separate world object” jest wyłączana), **Perspective while aiming with a scope** zmienia się na Third person, **Animated transitions** jest wyłączane, a V pochyla się w zakrętach tylko wtedy, gdy idzie lub biegnie wyprostowana bez broni. Mod nie odróżni wartości zapisanej jako stara domyślna od wybranej przez Ciebie, więc jeśli miałeś wyłączony ragdoll, wyłącz go ponownie w Mod Settings > Vehicles. Przy przejściu z dowolnej wersji 0.1.x ustawienia moda są jednorazowo przywracane do domyślnych przy pierwszym uruchomieniu, jak w 0.2.0, a komunikat na ekranie o tym informuje. Świeża instalacja nie wyświetla komunikatu. Dwa przypisania „Swap shoulder” pozostaną bez zmian.

**Gdy gra zaktualizuje się z 2.50 do 2.51:** zaktualizuj frameworki do wersji przeznaczonych dla 2.51 i zainstaluj UTPP 0.2.51 na 0.2.5. Ustawienia zostaną zachowane. Folder `r6/scripts/UTPP` zawiera od tej wersji tylko puste pliki i można go usunąć.

**Pliki ragdolla:** wersja 0.2.5 dodaje `utpp_ragdoll.archive` i `utpp_ragdoll.archive.xl`, które podmieniają pliki szkieletu gracza z gry (zobacz [Zgodność z innymi modami](#zgodność-z-innymi-modami)). Aby obejść się bez ragdolla, wyłącz go w Mod Settings > Vehicles; oba pliki zostają zainstalowane.

Przed instalacją lub aktualizacją UTPP zawsze zachowaj kopię swojej konfiguracji modów.

## Rozwiązywanie problemów

> [!TIP]
> Zmień **Animation pack** na **Game Animations**, aby sprawdzić, czy problem wynika z animacji UTPP, czy z czegoś innego.

<details>
<summary><b>Jeśli UTPP nie działa prawidłowo</b></summary>

- Sprawdź, czy Cyberpunk 2077 ma obsługiwaną wersję.
- Upewnij się, że Phantom Liberty jest zainstalowane.
- Sprawdź, czy wszystkie wymagane frameworki są zainstalowane i włączone.
- Upewnij się, że Vortex wdrożył zainstalowane mody.
- Sprawdź, czy nie pozostały pliki starszych wersji UTPP. Jeśli komunikat na ekranie mówi, że pliki moda do siebie nie pasują, zainstaluj cały mod ponownie.
- Po instalacji lub aktualizacji zależności uruchom grę ponownie.
- Przy podejrzeniu konfliktu sprawdź UTPP bez innych modów zmieniających trzecią osobę, animacje lub walkę.

Jeśli po aktualizacji gra się zawiesza lub zachowuje nietypowo, tymczasowo wyłącz UTPP i sprawdź, czy wymagane frameworki działają samodzielnie, zanim ponownie zainstalujesz mod.

</details>

## Jak zgłosić problem

<details>
<summary><b>Korzystanie z wbudowanych logów diagnostycznych</b></summary>

1. Otwórz **Mod Settings > Ultimate Third Person > General > Diagnostic logs** i wybierz **On for 5 minutes**. Komunikat na ekranie poinformuje o włączeniu logów.
2. Odtwórz problem w grze. Logi zbierają dane przez 5 minut rozgrywki (czas nie płynie w menu ani podczas pauzy), a następnie wyłączają się automatycznie. Możesz też wcześniej ustawić opcję na **Off**. Komunikat poinformuje o wyłączeniu logów i poda nazwę pliku raportu.
3. Otwórz folder `red4ext\logs` w katalogu gry. Plik `utpp-report-(date).txt` zawiera listę plików do wysłania. Spakuj je do ZIP-a i wyślij z krótkim opisem tego, co się wydarzyło.

Logi nie zawierają danych osobowych: ścieżki są zapisywane względem folderu gry, bez nazwy Twojego konta Windows.

**On until switched off** pozostawia logi włączone, także po ponownym uruchomieniu gry. Używaj tej opcji wyłącznie do długich testów i później ją wyłącz; nagrywanie póz zachowuje wtedy ostatnie 10 minut.

**Przy zgłaszaniu problemu podaj również:**

- Wersję Cyberpunk 2077
- Wersję UTPP
- Wersje zainstalowanych frameworków
- Konfigurację postaci i broni
- Stan ruchu lub walki, w którym pojawił się problem
- Zrzut ekranu lub nagranie, jeśli to możliwe

Czytelne i odtwarzalne zgłoszenia są szczególnie pomocne, gdy problem występuje tylko dla określonej broni, pozy, stanu ruchu lub zestawu modów.

</details>

## Zgodność z innymi modami

<details>
<summary><b>Szczegóły</b></summary>

UTPP może oddziaływać z modami zmieniającymi:

- Działanie kamery
- Lokomocję gracza
- Grafy animacji
- Celowanie i strzelanie
- Odrzut
- Obsługę broni
- Animacje przeładowania
- Deformacje ciała
- Przejścia między stanami walki

Nie można zagwarantować zgodności z każdym modem. Jeśli inny mod zmienia te same systemy co UTPP, tymczasowo go wyłącz i ponów test przed zgłoszeniem problemu.

UTPP zastępuje niektóre pliki podstawowej gry.

**Ragdoll (nowość w 0.2.5):** `utpp_ragdoll.archive` zastępuje pliki szkieletu gracza `player_woman_skeleton.rig` i `player_man_skeleton.rig` (z dodanymi bryłami ragdolla) oraz grafy animacji `player_base.animgraph` i `player_locomotion.animgraph`. Mod zastępujący te same pliki, zwłaszcza mod szkieletu lub ragdolla (np. `AMM_Props.archive`), koliduje z nim, a o tym, który zadziała, decyduje kolejność ładowania. Oba pliki są w jednym archiwum, żeby nie dało się zainstalować ich osobno. Jeśli potrzebujesz tamtego moda, usuń `utpp_ragdoll.archive` i `utpp_ragdoll.archive.xl`; ragdoll nie będzie wtedy działać, a zagra zwykła animacja przewrócenia z gry. Wyłączenie opcji w Mod Settings nie usuwa podmienionych plików.

**Walka wręcz i przeładowanie:** UTPP zastępuje też trzy grafy animacji podstawowej gry: `player_melee.animgraph` (animacja po sparowaniu ciosu dobierana dla każdego ataku; plik `utpp_melee_parried_graph.archive`, nowy w 0.1.1) oraz `player_ranged.animgraph` i `weapon.animgraph` (opcjonalne autorskie przeładowanie pistoletu Nue; plik `utpp_nue_reload.archive`). Mody zastępujące te same grafy kolidują z tymi plikami.

Na potrzeby diagnozy sprawdzaj UTPP z wymaganymi zależnościami, bez dodatkowych modów zmieniających trzecią osobę, animacje lub walkę. Po potwierdzeniu działania UTPP włączaj inne mody pojedynczo, aby znaleźć ewentualne konflikty.

</details>

## Znane ograniczenia

<details>
<summary><b>Szczegóły</b></summary>

Wersja 0.2.5 (oraz 0.2.51, ta sama wersja do gry 2.51) to piąte publiczne wydanie UTPP i nadal wczesny etap projektu.

Niektóre pozy, rodzaje broni, stany ciała, animacje fabularne i przejścia wymagają dalszego dopracowania. Efekt może też zależeć od konfiguracji postaci, broni i animacji.

Nie wszystkie planowane funkcje i systemy walki zostały już w pełni wdrożone.

Nadal mogą wystąpić:

- Deformacje w określonych pozach
- Przejścia wymagające dalszego wygładzenia
- Różnice między staniem, kucaniem i ruchem
- Ograniczenia dotyczące konkretnych rodzajów broni
- Broń dwuręczna: górna część ciała może nieznacznie pochylić się i przesunąć na początku lub końcu celowania
- Zmiany działania animacji spowodowane innymi modami
- Deformacje ramion i barków przy użyciu opcji Game Animations
- Funkcje planowane na kolejne wydania, ale jeszcze niewdrożone w pełni (np. garda i ciosy wręcz, młoty, monostruna, finiszery i obalenia, które zachowują oryginalne animacje gry)

Projekt rozwija się etapami, ze stałym naciskiem na jakość ruchu, ciągłość animacji, deformacje ciała i integrację walki.

</details>

## Znane problemy w 0.2.5

<details>
<summary><b>Szczegóły</b></summary>

Te problemy są znane w wersjach 0.2.5 i 0.2.51 i planowane do poprawy w kolejnych aktualizacjach. Nie musisz ich zgłaszać. Zmiany od wersji 0.2.0 opisano na [liście zmian](CHANGELOG.md). Lista obejmuje znane problemy z 0.2.0, które nadal obowiązują; nie wszystkie zostały ponownie sprawdzone.

- **Garda i ciosy wręcz:** postawa gardy oraz ciosy pięściami, Ostrzami Modliszkowymi i Rękami Goryla nie wyglądają jeszcze wystarczająco dobrze i zostaną przebudowane lub całkowicie zmienione w przyszłej wersji. Ruch nóg w gardzie i przy ruszaniu z niej został poprawiony, ale same animacje zostają bez zmian
- Ragdoll po potrąceniu przez pojazd: sprawdzony w grze tylko z męskim ciałem V i samochodem. V z kobiecym ciałem i motocykle nie były sprawdzane w grze. Podczas wstawania dłoń lub palec może na chwilę zapaść się w podłogę o około 1 cm, najwyraźniej w dwóch z ośmiu zmierzonych upadków; w pierwszych chwilach wstawania palec może przejść pod podłogę
- Ragdoll: archiwum zastępuje szkielet gracza i dwa grafy animacji, więc może kolidować z innymi modami szkieletu lub ragdolla (zobacz [Zgodność z innymi modami](#zgodność-z-innymi-modami)); o tym, który zadziała, decyduje kolejność ładowania
- Ślizg po masce: własny ślizg moda istnieje tylko dla V z kobiecym ciałem w sprincie z pustymi rękami lub pięściami. We wszystkich pozostałych przypadkach (męskie ciało, broń w ręku, inne prędkości) odtwarza się ślizg gry
- Przeskoki i wspinaczki: te opcje są nowe i sprawdzano je głównie na planszy testowej. Przy niektórych przeszkodach, kątach lub prędkościach nadal może zagrać przeskok lub wspinaczka gry, a z wyjętą bronią dłoń może nie spoczywać na krawędzi przeszkody. Po przeskoku lub wspinaczce w sprincie albo chodzie ciało może lekko się ślizgać, gdy biegniesz dalej
- Animacje postoju: kilka animacji może lekko zdeformować szyję lub bark
- Kolana: zabezpieczenia ograniczają ostre skręty kolan, ale kolano może nadal mocno się zgiąć w pojedynczych klatkach, np. przy schodzeniu po schodach
- Szybkie prostowanie po zakrętach: w niektórych stanach może nieco zwiększyć deformację łokcia lub barku
- Celowanie: przy szarpnięciach kamery i szybkich obrotach lufa może nieco bardziej zostawać za celownikiem, ponieważ celowanie jest wygładzane
- Głowa podążająca za kamerą: szyja V może się bardziej deformować, głównie u V z męskim ciałem (opcję można wyłączyć)
- Stopy: przy ruszaniu V może częściej zmieniać nogę prowadzącą; przy części obrotów i krótkich stuknięciach w bok podczas celowania mogą pojawić się większe korekty lub ślizganie stóp, głównie u V z męskim ciałem
- Stabilne stopy przy zwrotach i zatrzymaniach: obrót V z męskim ciałem w biegu może wyglądać nieco gorzej
- Naturalny obrót ciała przy celowaniu w ruchu: przy niektórych ruszeniach stopy mogą bardziej się ślizgać, a część dużych zmian kierunku wypada gorzej
- Rzadki crash kilka sekund po wczytaniu zapisu, w którym V siedzi w pojeździe; ponowne wczytanie działa
- Nóż: gdy kolejny cios kombinacji zaczyna się późno podczas chodzenia, ramiona mogą gwałtownie przeskoczyć między ciosami
- Ostrza Modliszkowe i Ręce Goryla: wyjęcie odtwarza oryginalną animację gry
- Młoty, monostruna, finiszery i obalenia zachowują oryginalne animacje gry
- Walka dwiema broniami jest w pierwszej wersji: przeładowanie korzysta z podstawowej animacji, a postawa wymaga dopracowania
- Kobieca sylwetka: widać ją, gdy V z kobiecym ciałem stoi i porusza się bez broni. Z wyjętą bronią, podczas wspinania i przeskoków oraz w animacjach odtwarzanych przez samą grę używana jest poprzednia sylwetka; przejście między nimi trwa ćwierć sekundy
- Celowanie przez lunetę: w trzeciej osobie (domyślnie) obraz wewnątrz lunety nie jest rysowany. Po wybraniu First person widok pierwszoosobowy utrzymuje się jeszcze przez około sekundę po zakończeniu celowania
- Lustra: w trzeciej osobie lustro, np. w mieszkaniu V, może pokazywać V bez twarzy lub głowy albo z niewłaściwymi włosami
- Broń dwuręczna: V mocno pochyla się do przodu w ruchu, a kolby niektórych karabinów nie sięgają ramienia; górna część ciała może nieznacznie pochylić się i przesunąć na początku lub końcu celowania
- Strzelby, karabiny snajperskie i precyzyjne oraz ciężkie karabiny maszynowe nie mają jeszcze animacji odrzutu UTPP
- Przeładowanie: w niektórych animacjach karabinów łokieć ręki podtrzymującej broń może gwałtownie przeskoczyć na jedną klatkę
- Ruch głowy: gdy kamera jest daleko za ramieniem V, głowa obraca się blisko granicy zakresu i może wyglądać sztywno
- Dash podczas sprintu korzysta z krótkich animacji uników i może wyglądać sztywno
- Stopnie terenu wyższe niż około 30 cm mogą na chwilę przerwać bieg
- Ślizg po masce samochodu z wyciągniętą bronią (ślizg gry): górna część ciała może odchylić się do tyłu
- Pojazdy: przy wysiadaniu z niektórych samochodów dolna część nogi może wejść w próg, a poza na chwilę się przesunąć
- Motocykl w kamerze pierwszoosobowej: ramiona i tułów mogą wyglądać na zniekształcone
- Sceny i dialogi domyślnie pozostają w trzeciej osobie i odtwarzają oryginalne animacje gry przeznaczone do widoku pierwszoosobowego: w części z nich ciało V może być zniekształcone. Włącz „First person in scenes and dialogues”, aby oglądać je w pierwszej osobie

</details>

## Podziękowania

Szczególne podziękowania dla społeczności modderskiej Cyberpunk 2077 i wszystkich twórców narzędzi, dokumentacji, analiz oraz zasobów, dzięki którym projekty takie jak UTPP mogą powstawać.

Dziękuję twórcom licencjonowanych animacji i materiałów technicznych, na których opiera się UTPP (zobacz [Licencję i credits](#licencja-i-credits)).

**Dziękuję każdemu, kto pobiera UTPP, testuje go, zgłasza błędy, dzieli się uwagami lub wspiera projekt. Wasze wsparcie pomaga kontynuować rozwój.**

<p align="center"><img src="docs/media/divider.svg" width="100%"></p>

# Dla programistów

## Struktura repozytorium

- `plugin/UTPP/` — sam mod.
  - `src/` — plugin RED4ext (`UTPP.dll`, C++20, Windows/MSVC).
  - `scripts/` — skrypty gry w redscript (`.reds`).
  - `cet/` — mody Cyber Engine Tweaks (Lua).
  - `archive/`, `archive-src/`, `input/` — zasoby ArchiveXL i definicja klawisza Input Loader.
  - `tests/` — testy offline logiki pluginu.
- `tools/` — narzędzia Python (z pomocnikami PowerShell) do przetwarzania animacji, przygotowania danych, testów, instalacji i pakowania wydań.
- `ue/` — skrypty eksportu z Unreal Engine.

## Wykorzystanie AI

<details>
<summary><b>Szczegóły</b></summary>

Projekt UTPP jest opracowywany i kierowany przez autora. Przy jego tworzeniu korzystano z generatywnej AI:

- Kod: większość pluginu, skryptów i narzędzi napisali agenci programistyczni AI pod kierunkiem autora
- Animacje: część przejść, wysiadania z pojazdów i animacji walki wręcz wygenerowano lokalnie przy użyciu NVIDIA Kimodo i MotionBricks
- Strona moda: logo, zwiastun i opis strony powstały z pomocą AI
- W samym modzie nie wykorzystano głosów, tekstur ani tłumaczeń AI. Polskie README przetłumaczono z pomocą AI.
- Nic w paczce nie pochodzi z innych modów ani nie zostało z nich opracowane bez zgody lub licencji

</details>

## Licencja i credits

Ultimate Third Person Project jest objęty prawami autorskimi (c) Daniel Maciej Pytel. Wszelkie prawa zastrzeżone, z wyjątkiem zakresu objętego licencjami zewnętrznymi.

- **Dane animacji.** Dostarczane z UTPP bazy Motion Matching, nakładki, tabele pokonywania przeszkód i pochylenia są autorską pracą. Oparto je na licencjonowanych zasobach GASPALS 1.2 autorstwa Polygon Hive, a następnie znacznie zmodyfikowano, rozszerzono, dostrojono i połączono z oryginalnymi animacjami Cyberpunk 2077. Zasoby GASPALS wykorzystano na podstawie zakupionej licencji.
- **Wygenerowane animacje.** Część przejść, wysiadania z pojazdów i animacji walki wręcz wygenerowano lokalnie przy użyciu NVIDIA Kimodo i NVIDIA MotionBricks (modele na licencjach odpowiednio NVIDIA Open Model License i NVIDIA Open Model Agreement, udzielanych przez NVIDIA Corporation). Żaden model NVIDIA nie jest dołączony.
- **Materiały pochodzące z Cyberpunk 2077.** Profile odrzutu broni i animacje, grafy oraz poprawki zasobów opracowane z animacji i zasobów Cyberpunk 2077 oraz dodatku Phantom Liberty (c) CD PROJEKT RED albo na ich potrzeby wywodzą się z zawartości gry. Nie zawierają gry i działają wyłącznie z jej legalną kopią.
- **Kod open source (MIT)** używany w `UTPP.dll`: RED4ext.SDK (c) 2020 – obecnie Octavian Dima (nagłówki API pluginu); cyberpunk-vr-port (c) 2026 dariulone (zaadaptowano logikę i offsety pamięci do uruchamiania animacji gracza); Motion-Matching (c) 2021 Daniel Holden (ponownie zaimplementowane algorytmy inercjalizacji i Motion Matching). Pełne teksty licencji znajdują się w [`THIRD_PARTY_NOTICES.txt`](THIRD_PARTY_NOTICES.txt) i są dołączane do każdego wydania.

Projekt nie jest powiązany z CD PROJEKT RED, Epic Games, Polygon Hive ani NVIDIA i nie jest przez te firmy oficjalnie wspierany.

## Autor

Daniel Maciej Pytel
