# Vehicle Architecture Brief — 8x8 Offroad Rover

Краткая шпаргалка по классам из `Source/rover/`: пайплайн кадра, зоны ответственности,
ключевые параметры для настройки в Blueprint-наследниках и дефолтные конфиги.

> Единицы: длины в см, углы в градусах, моменты в Н·м, силы в Н.
> Внутри компонентов происходит конверсия в нативные единицы UE5 (сила ×100, момент ×10000).

---

## 1. Карта файлов `Source/rover/`

| Файл | Назначение |
|---|---|
| `VehiclePawn.h/.cpp` | `AVehiclePawn` — пешка: шасси, камеры, ввод, руление, тормоза, регистрация кастом-физики |
| `VehiclePowertrainComponent.h/.cpp` | `UVehiclePowertrainComponent` — двигатель, КПП, раздатка, межосевой дифференциал (game thread) |
| `VehicleAxleComponent.h/.cpp` | `UVehicleAxleComponent` — ось: пара колёс, Ackermann, связь подвески, межколёсный дифференциал |
| `VehicleWheelComponent.h/.cpp` | `UVehicleWheelComponent` — колесо: свип, пружина/демпфер, продольные силы, визуал |
| `VehicleConfigData.h/.cpp` | `UVehicleEngineData`, `UVehicleTransmissionData`, `UVehicleWheelData` — DataAsset-конфиги |
| `VehicleTypes.h` | `EWheelSweepShape` (Sphere/Capsule), `FVehicleWheelTelemetry` |

---

## 2. Пайплайн кадра

```
Клавиша (Enhanced Input)
   |  OnThrottle/Brake/Steering -> AVehiclePawn: ThrottleInput / BrakeInput / RawSteeringInput / bHandbrakeActive
   |  OnLowRangeToggle -> Powertrain->ToggleLowRange();  OnDiffLockToggle -> ToggleCenterDiffLock()
   |  OnCameraToggle -> ToggleCameraView();  OnDebugDrawToggle -> SetTelemetryEnabled()
   v
AVehiclePawn::Tick (game thread) - строго в этом порядке:
   1) UpdateSteering      - FInterpConstantTo к RawSteeringInput (SteerSpeed / SteerReturnSpeed),
                            раздача углов: нормализованная команда (-1..1) умножается на MaxSteerAngleDeg КАЖДОЙ
                            рулевой оси -> все рулевые оси стартуют и доходят до полного выворота
                            одновременно (синхронное мультиосевое руление); каждой оси передается
                            её WheelBase = расстояние до якоря центра поворота, Ackermann L/R внутри оси
   2) UpdateDrivingInputs - Powertrain->SetThrottle(); BrakeInput * ServiceBrakeTorqueNm на все оси
                            + HandbrakeTorqueNm на оси с bHandbrakeAxle
   3) UpdateSuspensionSweeps - Axle->UpdateSuspensionSweeps() -> Wheel::UpdateSuspensionSweep():
                            SweepSingleByChannel (Sphere/Capsule), кэш contact point / normal /
                            PhysicalMaterial / длины подвески + chassis-relative геометрия
   4) Powertrain->UpdatePowertrain(dt):
                            сглаживание газа -> UpdateGearing (авто-КПП, R при WheelRPM < 60)
                            -> UpdateEngineRPM (omega колеса x КПП x главная x LOW -> RPM ->
                               FInterpTo -> clamp Idle..Max -> TorqueCurve - торможение двигателем)
                            -> DistributeDriveTorque (T = Tдв x КПП x главная x LOW x КПД;
                               split: при bCenterDiffLocked поровну, иначе по весу "на земле")
                            -> Axle->SetDriveTorque() -> Wheel::SetDriveTorque()
   5) DrawPawnTelemetry (если bShowDebugTelemetry)
   v
Субстепинг солвера: `rover.cpp` (StartupModule) принудительно включает `bSubstepping`
   (`MaxSubstepDeltaTime <= 1/60 c`, `MaxSubsteps >= 6`) — при dt > ~1/45 c явный демпфер неустойчив
Физический субстеп (physics thread, N субстепов на кадр)
   BodyInstance->AddCustomPhysics -> AVehiclePawn::CustomPhysics(СЫРОЙ dt, ChassisBody)
   dt-защита (Alt+Tab/пауза): dt > 0.1 c или ~0 ->
      Axle->ResetDamperState (скорость сжатия = 0 на кадр — демпфер без фантомного импульса)
   -> Axle->SimulateAxle(СЫРОЙ dt) — защита продублирована; внутри колеса: SafeDt =
      clamp(dt, 1/240, 1/30) только для математики скорости сжатия, а клампы устойчивости
      считают от СЫРОГО dt; + жесткий потолок вертикальной силы колеса
      (3.5 g доли массы шасси, min с MaxSuspensionForceN):
      1. Wheel::SimulateSuspension - длина подвески пересчитывается от ТЕКУЩЕГО трансформа
         шасси к кэш-точке контакта -> F = k*compression + c*velocity + bumpstop ->
         AddForceAtPosition (N x 100); продольные: drive - brake - rolling resistance ->
         clamp по кругу трения (mu * Load) -> AddForceAtPosition;
         интеграция omega колеса (WheelInertia) + сцепление с rolling speed по режимам:
          STICK (не насыщено) - точный snap omega к rolling speed при слипе <= 3 рад/с
          (иначе быстрый interp rate 40); SLIDE (насыщено: грязь, ручник) - мягкое вязкое
          сцепление rate 12, пробуксовка/блокировка сохраняются; рабочий тормоз клампится
          мини-ABS до BrakeABSGripUsage x mu x Load x R (пятно контакта не насыщается),
          ручник/auto-hold идут отдельным каналом БЕЗ клампа (блокировка по дизайну);
          тормоз не переламывает знак omega за субстеп; VisualSpinAngleDeg интегрируется
          В СУБСТЕПЕ (при stick = точный пробег земли, меш не скользит относительно кузова)
      2. Axle->ApplyCouplingForces - AxleDependency: ARB (0.1-0.4), solid beam (0.8-1.0, x2)
      3. Axle->CoupleWheelSpeeds - при bAxleDiffLocked оба omega тянутся к среднему (rate 25)
   v
TG_PostPhysics (game thread)
   Wheel::TickComponent -> UpdateVisualTransform: TireMesh на дуге мнимого рычага
   (дуга ≤ SwingArmArcMaxForwardCm, ArmLayout), кватернион Steer(Yaw) x Spin(Y) x Camber(X) [x Mirror(Z, 180°)
   на правой стороне]; угол Spin уже проинтегрирован в субстепах физики (tick только читает)
```

### Потоковый контракт (не нарушать)

| Этап | Поток | Что делает |
|---|---|---|
| Свипы, торкоманды, RPM/КПП | Game thread (`Tick`) | Кэш контактов + команды на кадр |
| Силы пружины/шины, интеграция ω | Physics thread (`CustomPhysics`, субстеп) | Только чтение кэша, `AddForceAtPosition` по текущему трансформу шасси |
| Визуал колеса | Game thread (`TickComponent`, `TG_PostPhysics`) | Только трансформ `TireMesh` |

---

## 3. Классы и ключевые UPROPERTY

### 3.1 `AVehiclePawn`

Корень: `Chassis` (UStaticMeshComponent, `SimulatePhysics = true`, профиль `"Vehicle"`).
В `BeginPlay`: масс-оверрайд + `COMNudge`, автопоиск осей (сортировка по локальному X,
спереди назад), расчёт рулевой геометрии: якорь центра поворота (самая задняя невертуемая
ось; если рулятся все — на полспана позади задней рулевой) и пер-осная эффективная база =
расстояние оси до якоря (`WheelBaseCm` = база передней рулевой оси до якоря),
регистрация `AddCustomPhysics`, `Powertrain->Initialize(drivenAxles)`.
Плюс: сглаживание руля, раздача тормозов, две камеры (Chase / Wheel close-up, клавиша C),
`AutoPossessPlayer = Player0`, runtime-фолбэк инпута без ассетов.

| UPROPERTY | Дефолт | Что настроить в BP |
|---|---|---|
| `Chassis` (меш) | пусто | Задать меш шасси с коллизией |
| `ChassisMassKg` | 3000 | Масса (SetMassOverride — масса меша игнорируется) |
| `CenterOfMassOffset` | (0, 0, −15) см | Ниже для высоких кузовов |
| Оси `UVehicleAxleComponent` ×N | — | Добавить компоненты на позиции осей; порядок и база считаются сами |
| `SteerSpeedDegPerS` / `SteerReturnSpeedDegPerS` | 120 / 180 | Отзывчивость руля, °/с |
| `ServiceBrakeTorqueNm` / `HandbrakeTorqueNm` | 3000 / 5000 | На колесо, Н·м |
| `WheelCameraAxleIndex` | 0 | Какая ось в close-up камере (следит за левым колесом) |
| `DefaultMappingContext` + 8 InputActions | null | Опционально; иначе runtime-фолбэк (ниже) |
| `bShowDebugTelemetry` | false | F3 в рантайме |

Клавиши runtime-фолбэка: **W/S** газ (S = назад), **Space** тормоз, **A/D** руль,
**LShift** ручник, **L** понижайка, **K** межосевая блокировка, **F3** телеметрия, **C** камера.

### 3.2 `UVehiclePowertrainComponent`

«Мозг» трансмиссии на game thread (собственного тика нет — вызывается пешкой):
RPM выводится из средней угловой скорости ведущих колёс (`omega × КПП × главная × LOW`,
`FInterpTo`, clamp Idle..Max) → момент из `TorqueCurve` (fallback — синус-арка 150..300 Н·м)
→ авто-КПП (R/1..N, ShiftUp/Down RPM, cooldown; реверс только при WheelRPM < 60)
→ раздатка LOW/HIGH → межосевой дифференциал → раздача по осям с `bDriven = true`:
при `bCenterDiffLocked` поровну, иначе по весу «колёса на земле».

| UPROPERTY | Значение по умолчанию | Примечание |
|---|---|---|
| `EngineConfig` (`UVehicleEngineData`) | null → transient-фолбэк | Idle 800 / Max 6500 RPM, `TorqueCurve` (X=RPM, Y=Н·м), торможение двигателем 80 Н·м, RPMInterp 6, throttle interp 12 |
| `TransmissionConfig` (`UVehicleTransmissionData`) | null → transient-фолбэк | GearRatios {3.8, 2.4, 1.6, 1.15, 0.9}, Reverse 3.2, bAutoGearbox true, ShiftUp 5400 / ShiftDown 1900, cooldown 0.6 c, FinalDrive 4.4, LOW ×2.7, КПД 0.85 |

### 3.3 `UVehicleAxleComponent`

Пара колёс создаётся как subobject'и и ставятся на ±`TrackWidthCm`/2 (**лево = −Y**;
перестановка на BeginPlay и в `PostEditChangeProperty`).
В `BeginPlay` (**до** `Super::BeginPlay()`) ось раздаёт обоим колёсам единую симметричную
конфигурацию: `WheelData` + `TireMeshOverride` → `Wheel::SetAxleConfiguration()`.
Единый меш шины смоделирован лицевой стороной наружу в одну сторону, поэтому правому колесу
ось дополнительно выставляет зеркальный разворот (`Wheel::SetTireMeshMirrored`, 180° вокруг
собственной вертикальной оси меша, переключатель `bMirrorRightTireMesh`; только визуал —
физика, спин и камбер не затронуты).
Править колесо напрямую нельзя: его `WheelConfig`/`TireMeshOverride` — read-only
(`VisibleAnywhere`, `Transient`), источник истины — ось. Свойства колёс **не мутируются**
в `PostEditChangeProperty`/`OnRegister` (иначе `ensure` из панели Details).
Функции: Ackermann-раздача углов (`AckermannFactor`, геометрия от TrackWidth + WheelBase,
где WheelBase оси = её расстояние до якоря центра поворота, задаваемое пешкой; при 2+
рулевых осях пешка раздаёт НОРМАЛИЗОВАННУЮ команду -1..1 и каждая ось умножает её на
свой `MaxSteerAngleDeg` — все оси достигают полного выворота одновременно), связь
подвески `AxleDependency` (0 — независимая, 0.1–0.4 — антироллбар,
0.8–1.0 — жёсткий балочный мост), `AntiRollBarStiffnessNPerCm`,
блокировка межколёсного `bAxleDiffLocked` (смешивание ω к среднему, rate 25),
пересылка drive/brake/steer колёсам.

| UPROPERTY | Дефолт | Примечание |
|---|---|---|
| Позиция компонента по X | — | Задаёт позицию оси; рулевая геометрия (якорь центра поворота + пер-осная база до якоря) считается сама |
| `WheelData` (`UVehicleWheelData`) | null → shared defaults | Единый ассет тюнинга для **обоих** колёс оси (push в BeginPlay); null = оба колеса на общих transient-дефолтах |
| `TireMeshOverride` | null | Единый визуальный меш шины для обоих колёс (**без него колёса невидимы**) |
| `bMirrorRightTireMesh` | true | Разворот меша **правого** колеса на 180° по вертикали (лицевая сторона наружу на обеих сторонах); выключить для бок-симметричного меша |
| `TrackWidthCm` | 160 | Колея, колёса переставляются автоматически |
| `MaxSteerAngleDeg` | **0** | 0 = ось не рулевая! Для передних осей задать 30–45 |
| `AckermannFactor` | 0.6 | 0 = параллельно, 1 = чистый Ackermann |
| `AxleDependency` | 0.2 | Режим подвески оси |
| `AntiRollBarStiffnessNPerCm` | 1200 | Н на см разницы сжатия L/R |
| `bDriven` | true | Получает момент от раздатки |
| `bHandbrakeAxle` | false | Обычно задние оси |
| `bAxleDiffLocked` | false | Блокировка межколёсного (кнопка K блокирует **межосевой** в Powertrain — это другое) |

### 3.4 `UVehicleWheelComponent`

Свип вместо рейкаста (`SweepSingleByChannel`, Sphere/Capsule) → кэш контакта.
В субстепе: Hooke `F = −k·x − c·v` + bump-stop (только толкает, ≥ 0),
продольная сила (drive − brake − rolling resistance) с клампом по кругу трения
`SurfaceFriction × NormalLoad` (friction из `UPhysicalMaterial` под пятном контакта).
Рабочий тормоз проходит мини-ABS: кламп до `BrakeABSGripUsage × μ × Load × R`, пока колесо
катится по земле — пятно контакта не насыщается, колёса крутятся точно с землёй до полной
остановки; ручник и auto-hold идут отдельным каналом БЕЗ клампа (блокировка по дизайну).
Интеграция ω (WheelInertia) с двумя режимами контакта:
- **STICK** (спрос в пределах круга трения): при |слипе| ≤ 3 рад/с ω = rolling speed **точно**
  (меш синхронен кузову, в т.ч. при торможении до нуля), при большом слипе — быстрый
  interp (rate 40, сходимость 1–2 кадра: приземление, сброс газа после буксования);
- **SLIDE** (круг насыщен: грязь, ручник): свободная интеграция + мягкое сцепление rate 12 —
  пробуксовка/блокировка сохраняются (точка расширения под слип-кривую).
Визуал: `TireMesh` (NoCollision) на дуге качания — вылет нарастает квадратично от сжатия,
насыщается на полном ходу `TravelLengthCm`, величина жёстко ограничена `SwingArmArcMaxForwardCm`
(0 = дуга выключена). `ArmLayout` задаёт плоскость дуги и смысл знака:
`Longitudinal` — вдоль кузова (X; «+» = шарнир впереди колеса, «−» = позади);
`Transverse` — поперёк кузова (Y; «+» = шарнир со стороны центральной линии, «−» = наружу;
внутреннее направление зеркалится автоматически: +Y на левом, −Y на правом колесе)
+ camber при сжатии;
угол спина интегрируется В СУБСТЕПЕ (physics thread), тик только читает;
правая сторона получает разворот меша на 180° вокруг вертикали (`bMirrorRightTireMesh` на оси;
зеркальный кватернион — **внутренний** множитель после Steer x Spin x Camber, так что
направление вращения и крен остаются идентичными левой стороне).

Защита от «взрыва» физики (Alt+Tab / пауза / низкий FPS, четыре уровня):

1. **Физика и субстепинг настраиваются кодом** (`rover.cpp`, `FROVERGameModule::StartupModule`,
   до создания любых PIE-миров): CDO `UPhysicsSettings` → `bSubstepping = true`,
   `MaxSubstepDeltaTime <= 1/60 c`, `MaxSubsteps >= 16`, `MaxPhysicsDeltaTime <= 1/30 c`
   (кэп кадрового физ.шага: без него фоновый кадр длиной 0.3–1 c продвигает солвер на весь
   кадр — субстепы упираются в `MaxSubsteps` и растут за окно устойчивости, а свипы контактов
   устаревают на ту же величину; устаревшие якоря + антироллбар = петля раскачки с переворотом).
2. **dt-клампы устойчивости в `Wheel::SimulateSuspension`**: сырой dt субстепа идёт вниз
   от `CustomPhysics`; `SafeDt = clamp(dt, 1/240, 1/30)` — только для деления скорости сжатия,
   клампы считают от СЫРОГО dt: `c_eff <= 0.9·2·m/(100·dt)`, бюджет `k_пружина+bump <=
   max(m·(1.8/dt)²/100, k_floor)` (m = доля массы шасси на колесо,
   `Axle::SetSprungMassPerWheelKg`). **`k_floor = 2·m·g/Travel`** — пружина не смягчается ниже
   статически необходимой, иначе шасси проседает на землю и коллизия начинает бороться
   с подвеской (раскачка/переворот на троттлящихся кадрах). При dt ≤ 1/60 c клампы — no-op.
   Тормозной момент не переламывает знак omega за субстеп.
3. **Guard фоновых кадров** (`VehiclePawn::Tick`): `DeltaSeconds > 0.1` → `bBackgroundFrame` →
   `CustomPhysics` обнуляет скорость сжатия на весь кадр (`ResetDamperState`), чтобы устаревшие
   якоря контактов не вкинули фантомные скорости. Кадр с субстеп-dt `> 0.1 c` или ~0 — то же.
4. **Жесткий потолок вертикальной силы одного колеса** (пружина + демпфер + бамп-стоп):
   3.5 g доли массы шасси = `3.5 * ChassisMassKg * 980 / TotalWheels` (нативные кг·см/с²;
   кэш `Axle::HardVerticalForceCapN`, `ComputeHardForceCap` на BeginPlay) — в `SimulateAxle`
   `min` с настраиваемым `MaxSuspensionForceN`; тем же потолком ограничена и сила
   AxleDependency-связи (антироллбар / балка).

Телеметрия частоты физики: раз в секунду `LogTemp: Warning: [ROVER] phys: frameDt=... substeps=...
dt=min..max speed=... omega=... grounded=... maxLoad=... Z=...` — истина о том, какие dt солвер
реально скармливает подвеске на фоновых кадрах.

| UPROPERTY | Дефолт | Примечание |
|---|---|---|
| `WheelConfig` (`UVehicleWheelData`) | null | **Read-only, `Transient`** — приходит с оси (`Axle::WheelData`, push в BeginPlay); null → общие transient-дефолты |
| `SweepChannel` | **ECC_Visibility** | Земля должна блокировать этот канал |
| `bSweepComplex` | true | Per-poly свип |
| `TireMeshOverride` | null | **Read-only** — меш шины задаётся на оси (`Axle::TireMeshOverride`), применяется в `SetAxleConfiguration` |

`UVehicleWheelData` (подвеска / свип / шина / визуал):

| Параметр | Дефолт | Параметр | Дефолт |
|---|---|---|---|
| `RestLengthCm` | 40 | `SpringRateNPerCm` | 4000 |
| `TravelLengthCm` | 24 | `DamperRateNPerCmPerS` | 400 |
| `BumpStopStiffnessNPerCm` | 30000 | `SweepShape` | Capsule |
| `SweepRadiusCm` | 16 | `CapsuleHalfHeightCm` | 10 |
| `WheelRadiusCm` | 40 | `WheelInertia` | 1.5 кг·м² |
| `RollingResistanceCoeff` | 0.015 | `RollingResistanceCurve` | null (константа 1) |
| `bServiceBrakeABS` | true | `BrakeABSGripUsage` | 0.9 |
| `ArmLayout` | Longitudinal | `SwingArmArcMaxForwardCm` | 4 |
| знак дуги: «+» = шарнир вперёд/внутрь, «−» = назад/наружу | — | `CamberAtFullTravelDeg` | 8 |

---

## 4. Дефолты из коробки (`VehicleConfigData`)

Сам `VehicleConfigData.cpp` задаёт один параметр, остальное — инициализаторы заголовка:

| Ассет | Значения |
|---|---|
| **Transmission** (cpp-ctor) | `GearRatios = {3.8, 2.4, 1.6, 1.15, 0.9}` |
| **Transmission** (h) | Reverse 3.2, `bAutoGearbox = true`, ShiftUp 5400 / ShiftDown 1900 RPM, cooldown 0.6 c, FinalDrive 4.4, LowRange ×2.7, КПД 0.85 |
| **Engine** | Idle 800 / Max 6500 RPM, RPMInterp 6, `TorqueCurve = null`, торможение двигателем 80 Н·м, throttle interp 12 |
| **Wheel** | Rest 40 / Travel 24 см, Spring 4000 Н/см, Damper 400 Н/(см/с), BumpStop 30000, Capsule 16/10 см, R колеса 40 см, инерция 1.5, Crr 0.015, дуга ≤ 4 см (`SwingArmArcMaxForwardCm`, `ArmLayout` = Longitudinal, «+» = шарнир вперёд), Camber 8°, ABS вкл 0.9·μ |

Прочие дефолты кода: масса 3000 кг, COM −15 см, колея 160 см, AxleDependency 0.2,
ARB 1200, тормоз 3000 / ручник 5000 Н·м, руль 120/180 °/с, boom камеры 800 см.

---

## 5. Чек-лист первого запуска PIE

1. **Машина не рулится**: у всех осей `MaxSteerAngleDeg = 0`. Задать > 0 минимум передней оси.
2. **Кривая момента пустая** — работает fallback-арка (150 → ~300 → 150 Н·м синусом между
   Idle и Max). Едет, но для тюнинга назначить `TorqueCurve`.
3. **Статический прогиб ≈ 0.9 см** (3000 кг / 8 колёс ≈ 3680 Н на колесо ÷ 4000 Н/см):
   подвеска сидит у полного вылета — жёстко, но стабильно. Для мягкости снижать
   `SpringRateNPerCm` (400–1000) или поднимать массу.
4. **Свип по каналу Visibility**: тестовая земля обязана блокировать Visibility, иначе все
   колёса в full droop (`bIsGrounded = false`), тяги нет — машина лежит на коллизии шасси.
5. **Колёса невидимы**, пока на **оси** не назначен `TireMeshOverride` (или меш прямо в
   `TireMesh`). По отдельности колесо не настраивается: `WheelConfig`/`TireMeshOverride`
   read-only — ось перезаписывает их в `BeginPlay`, так что пара L/R всегда симметрична.
6. **Задний ход включается только на месте** (WheelRPM < 60): S на ходу = торможение
   двигателем, не реверс.
7. Инпут-ассеты можно не создавать: при пустых ссылках строится runtime-контекст
   (раскладка в п. 3.1). Ввод работает сразу.
8. Подвеска только толкает (`SuspensionForceN >= 0`), в воздухе полный вылет;
   торможение с мягким знаком (deadzone 30 см/с) — без дрожи на месте.
9. Меш колеса «проскальзывает» при торможении/остановке = контакт насыщен (SLIDE).
   Рабочий тормоз по умолчанию клампится мини-ABS (`bServiceBrakeABS`,
   `BrakeABSGripUsage` на `UVehicleWheelData`) — колёса катятся точно с землёй; телеметрия
   колеса показывает `slip` и режим `stick|SLIDE`. Ручник и auto-hold блокируют колёса
   сознательно (без ABS).
10. Chassis использует профиль коллизии **"Vehicle"** и масс-оверрайд через
   `SetMassOverride` — масса из ассета меша игнорируется, крутить `ChassisMassKg`.

---

## 6. Отладка / телеметрия

Один флаг на всю машину — `bShowDebugTelemetry` (или F3 в рантайме):
- Pawn: строка Speed / Wheels grounded / RPM / Gear / Range / CenterDiff над кузовом;
- Axle: линия между точками контакта L/R + steer/dependency/diff-lock (cyan = open, yellow = locked);
- Wheel: линия хардпоинт→контакт (green = grounded, red = airborne), сфера контакта,
  compression % / load N / omega / slip рад/с / stick|SLIDE.

Вся debug-геометрия (линии, сферы, оси координат) рисуется с
`DepthPriority = SDPG_Foreground` — **depth-тест отключен**, телеметрия видна сквозь кузов,
рельеф и препятствия. Wheel дополнительно визуализирует свep подвески: серая ось полного
хода (хардпоинт → rest length) и форма свера (сфера для Sphere, две сферические «кепки» +
соединительная линия для Capsule) в текущей позиции колеса.

Снапшот состояния колеса для HUD/BP: `Wheel->GetTelemetry()` → `FVehicleWheelTelemetry`.
