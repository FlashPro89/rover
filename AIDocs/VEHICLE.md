# Vehicle Architecture Brief — 8x8 Offroad Rover

Краткая шпаргалка по классам из `Source/rover/`: пайплайн кадра, зоны ответственности,
ключевые параметры для настройки в Blueprint-наследниках и дефолтные конфиги.

> Единицы: длины в см, углы в градусах, моменты в Н·м, силы в Н.
> Внутри компонентов происходит конверсия в нативные единицы UE5 (сила ×100, момент ×10000).

---

## 1. Карта файлов `Source/rover/`

| Файл | Назначение |
|---|---|
| `VehiclePawn.h/.cpp` | `AVehiclePawn` — пешка: шасси, камеры, ввод, руление (сглаживание на GT), тормоза; `AsyncPhysicsTickActor` — вся симуляция на physics thread (60 Гц) |
| `RoverCharacter.h/.cpp` | `ARoverCharacter` — пешка от 3-го лица «пешком»: WASD/мышь/прыжок (runtime-фолбэк инпута), клавиша **F** — посадка в ближайший свободный `AVehiclePawn` (горизонталь ≤ 550 см, |dZ| ≤ 350 см); нет машины в зоне, но она есть на уровне — **F**/**R** мгновенный «recall» в неё; подсказки `Press [F] to Enter Vehicle` / `Press [R] to Recall to Vehicle` (п. 3.7) |
| `VehiclePowertrainComponent.h/.cpp` | `UVehiclePowertrainComponent` — двигатель, КПП, раздатка, межосевой дифференциал (game thread) |
| `VehicleAxleComponent.h/.cpp` | `UVehicleAxleComponent` — ось: пара колёс, Ackermann, связь подвески, межколёсный дифференциал |
| `VehicleWheelComponent.h/.cpp` | `UVehicleWheelComponent` — колесо: свип, пружина/демпфер, продольные силы, боковой stick-якорь покоя, визуал |
| `VehicleWaterBody.h/.cpp` | `AVehicleWaterBody` — водная зона: бокс-объём (QueryOnly, транспорт физически не блокирует), опциональный меш зеркала, плотность, локальный вектор течения; GT-снапшот трансформа под мьютексом → физический поток читает только его (`SampleWaterAt`) |
| `VehicleBuoyancyComponent.h/.cpp` | `UVehicleBuoyancyComponent` — плавучесть кузова-лодки: понтоны (Архимед по нормали зеркала), drag против течения, угловой drag, гребной эффект колёс (physics thread) |
| `VehicleConfigData.h/.cpp` | `UVehicleEngineData`, `UVehicleTransmissionData`, `UVehicleWheelData`, `UVehicleBuoyancyData` (PrimaryDataAsset) — DataAsset-конфиги |
| `VehicleTypes.h` | `EWheelSweepShape` (Sphere/Capsule), `FVehicleWheelTelemetry` |

---

## 2. Пайплайн кадра (нативный async physics, фиксированные 60 Гц)

Вся физика вездехода выполняется в **нативном асинхронном физическом тике** UE 5.9:
`AVehiclePawn::AsyncPhysicsTickActor` на Physics Thread с СТРОГО фиксированным шагом
(`DeltaTime` == `Async Fixed Time Step Size` = `0.016667 c` из Project Settings →
Tick Physics Async = True, Substepping = False). Рендер-FPS больше не влияет на симуляцию:
пауза/Alt+Tab/просадка кадра не растягивают шаг солвера — async-тик продолжает идти на 60 Гц.

```
Клавиша (Enhanced Input)
   |  OnThrottle/Brake/Steering -> AVehiclePawn: ThrottleInput / BrakeInput / RawSteeringInput / bHandbrakeActive
   |  OnLowRangeToggle -> Powertrain->ToggleLowRange();  OnDiffLockToggle -> ToggleCenterDiffLock()
   |  OnAxleDiffLockToggle -> ToggleAxleDiffLock() - флаг bAxleDiffLocked в снапшоте команд (-> все оси)
   |  OnCameraToggle -> ToggleCameraView();  OnDebugDrawToggle -> SetTelemetryEnabled()
   v
AVehiclePawn::Tick (game thread, TG_PostUpdateWork - ТОЛЬКО ввод/камера/дебаг; тик идёт в самом
   конце кадра, когда все визуальные компоненты уже размещены движком):
   1) UpdateSteering       - FInterpConstantTo к RawSteeringInput -> нормализованная команда
                             SteeringInput (-1..1). Раздача углов по осям НЕ здесь (см. physics thread)
   2) PublishControlCommands - reverse-as-brake маршрутизация (скорость по GT-зеркалу физики),
                             снимок команд {Throttle, Brake, Steer, Handbrake} под
                             FCriticalSection -> PendingControlCommand
   3) UpdateCameraOrbit    - орбита chase-камеры
   4) 1 Hz flush лога async-тика + DrawPawnTelemetry (DrawDebugString/COM; оси и трансмиссия
                             рисуют свою телеметрию здесь же). ВСЕ якоря - от ИНТЕРПОЛИРОВАННЫХ
                             визуальных трансформов: кузов/трансмиссия через
                             Chassis->GetComponentTransform().TransformPosition(LocalOffset),
                             колесо - от мирового трансформа TireMesh. Движок в режиме Tick Physics
                             Async САМ интерполирует scene-component трансформы на рендер-частоте,
                             а сырые точки из physics thread шагают на 60 Гц = прыжки текста
   v
AVehiclePawn::AsyncPhysicsTickActor(dt = 0.016667 FIXED, physics thread) - ЕДИНСТВЕННАЯ точка симуляции:
   0) Снимок команд под FCriticalSection (5 POD-чисел, без UObject-указателей)
   1) Рулевая раздача: каждой рулевой оси Axle->SetSteerAngleNormalized(Steer, WheelBase оси)
      (Ackermann L/R внутри оси; все рулевые оси доходят до полного выворота одновременно)
   2) Powertrain->SetThrottle + UpdatePowertrain(dt): сглаживание газа -> UpdateGearing (авто-КПП,
      R при WheelRPM < 60, auto brake hold: снятие по СЫРОМУ газу в сторону включённой передачи, зацепление под тем же гейтом) -> UpdateEngineRPM (omega колёс x КПП x главная x LOW
      -> WheelDrivenEngineRPM -> [режим трогания: газ + медленные колёса на R/1 - сцепление проскальзывает, RPM к цели Lerp(1100, 2600, Throttle), момент x гидротрансформатор 1.6..1.0] -> RPM -> FInterpTo -> clamp Idle..Max -> TorqueCurve - торможение двигателем)
      -> DistributeDriveTorque (split: bCenterDiffLocked -> поровну; open -> по весу "на земле"
         с преднатягом 0.25 для вывешенной оси - момент на вывешенное колесо НЕ обнуляется)
      -> Axle->SetDriveTorque() -> Wheel::SetDriveTorque()
   3) Тормоза на оси: Service (через ABS-кап колес), Handbrake/AutoHold (без ABS, по дизайну);
      снапшот газа оси -> колёсам (SetThrottleCommand: гейт стояночного убийцы спина)
   4) На каждую ось: пуш команд из снапшота (SetThrottleCommand / SetBrakeTorque /
      SetHandbrakeTorque / SetAxleDiffLocked), затем Axle->SimulateAxle(dt, ChassisPTBody)
      (ChassisPTBody - живой хендл
      Chaos::FRigidBodyHandle_Internal из FSingleParticlePhysicsProxy::GetPhysicsThreadAPI(),
      решается пешкой ОДИН раз на тик; никаких FPhysicsCommand::ExecuteRead/ExecuteWrite - они
      game-thread-only и читают устаревшую GT-позу):
      a. Wheel::UpdateSuspensionSweep(ChassisPTBody): поза кузова напрямую из хендла
         (X()/R() - актуальное состояние солвера этого же сабстепа); свип через
         FPhysicsInterface::GeomSweepSingle по сцене (Sphere/Capsule, кузов игнорируется
         кэш-фильтром owner) -> свежие contact point / normal / PhysicalMaterial / длина подвески
      b. Wheel::SimulateSuspension(dt, ChassisPTBody): скорость в пятне контакта и масса тоже
         напрямую из хендла (V()/W()/M()); клампы устойчивости + НЕЯВНЫЙ знаменатель
         Denominator = 1 + (c*dt + k*dt^2) / (m*100); вертикальная сила стойки
         (пружина + демпфер + бамп-стоп) / Denominator -> AddForce + AddTorque((хардпоинт-CoM)xF)
         В ХАРДПОИНТ (верхняя опора стойки); продольные (drive - brake - rolling resistance) +
         боковые силы -> AddForce + AddTorque В CONTACT POINT (полная тяга при старте с места;
         боковое сцепление = вязкая модель + stick-якорь покоя: ниже 60 см/с щётка протектора держит
         статику (потолок мю·LateralGripScale·Load, при срыве якорь ползёт за колесом), выше - чистая вязкость); все силы в нативных
         кг·см/с² (Н × 100) и аккумулируются в солвер-тело ТЕКУЩЕГО сабстепа;
         интеграция omega (STICK/SLIDE как раньше), spin-угол визуала интегрируется здесь же
      c. Axle->ApplyCouplingForces - AxleDependency (ARB 0.1-0.4, solid beam 0.8-1.0 x2),
         пара +F/-F через AddForce/AddTorque (Up из R() текущей позы)
      d. Axle->CoupleWheelSpeeds - при bAxleDiffLocked оба omega ЖЁСТКО = среднему ((L+R)*0.5,
          момент оси и так делится 50/50) - диагональное вывешивание тянет загруженными колёсами
   5) Powertrain->ApplyCenterDiffLockCoupling - жёсткая межосевая синхронизация под K (см. п. 3.2)
   6) Buoyancy->SimulateBuoyancy(dt, ChassisPTBody, WorldWaterBodies, Axles) - ПОСЛЕ осей и
      center-diff (видит свежие кэши свипов и финальные omega): для каждого понтона из
      UVehicleBuoyancyData.PontoonLocalOffsets - опрос всех AVehicleWaterBody (побеждает зона
      с МАКСИМАЛЬНОЙ глубиной = бесшовный стык каскадных секций), Архимед rho*g*V*s01 вдоль
      нормали зеркала в точку понтона (AddForce+AddTorque), линейный drag против течения
      (RelVel = PointVel - FlowVel - течение честно сносит вбок и вниз по руслу); ВСЕ drag-члены
      (линейный, вертикальный flat-bottom, угловой) интегрируются НЕЯВНО F = -c·v/(1 + c·dt/m) -
      демпфер не может обратить скорость/спин за шаг: первое касание воды с разгона тормозит,
      но не отбрасывает назад; каждое вращающееся колесо с погружённой нижней кромкой - гребная
      тяга вдоль ПРОЕКЦИИ WheelForward на плоскость зеркала (scale * swept_mass * slip_м/с,
      slip = (omega*R - Dot(RelWaterVel, PaddleDir))/100, кламп ±MaxPaddleForcePerWheelN на
      колесо) - гребля толкает корпус по воде, не подбрасывая вверх. Всё - чистый Physics-Thread
      API + снапшоты зон (GT-тик самой зоны обновляет снапшот - движущиеся/повёрнутые секции
      работают)
   v
TG_PostUpdateWork (game thread, конец кадра - после всех тиков и интерполяции визуала)
   AVehiclePawn::Tick -> ввод/камера + DrawPawnTelemetry (якоря - интерполированный трансформ
   Chassis: TransformPosition(LocalOffset))
   Wheel::TickComponent -> UpdateVisualTransform: TireMesh на дуге мнимого рычага
   (дуга ≤ SwingArmArcMaxForwardCm, ArmLayout), кватернион Steer(Yaw) x Camber(X) x Spin(Y)
   [x Mirror(Z, 180°) на правой стороне]; Spin - ВНУТРЕННИЙ множитель (меш крутится вокруг
   собственной оси; спин между Steer и Camber вращал наклонённую камбером ось вокруг
   родительской Y = биение с амплитудой ∝ camber ∝ сжатия подвески); угол Spin уже
   проинтегрирован в физическом тике
   (tick только читает); здесь же DrawDebugTelemetry колеса (DrawDebug - только game thread):
   контакт/текст = TireMesh->GetComponentLocation() минус WheelRadiusCm по up шасси
   (Wheel->GetVisualContactPointWorld()), НЕ сырой CachedImpactPoint (60 Гц кэш = прыжки)
```

### Потоковый контракт (не нарушать)

| Этап | Поток | Что делает |
|---|---|---|
| Ввод, сглаживание руля, reverse-as-brake, камеры | Game thread (`Tick`) | Снимок команд под `FCriticalSection` |
| Рулевая раздача, RPM/КПП, свипы, силы подвески/шин, интеграция ω, плавучесть/гребные колёса | Physics thread (`AsyncPhysicsTickActor`, фиксированные 60 Гц) | Чистый Physics-Thread API: `FSingleParticlePhysicsProxy::GetPhysicsThreadAPI()` -> `Chaos::FRigidBodyHandle_Internal` (`X/R/V/W/M`, `AddForce/AddTorque` в кг·см/с²), свип `FPhysicsInterface::GeomSweepSingle`; БЕЗ `FPhysicsCommand::ExecuteRead/Write` |
| Визуал колеса + ВСЯ DrawDebug-телеметрия | Game thread (`TickComponent` + `Tick` пешки - TG_PostUpdateWork, конец кадра) | Только трансформ `TireMesh` и DrawDebug*; якоря - интерполированные визуальные трансформы (`Chassis->GetComponentTransform()`, мир `TireMesh`), НЕ physics-thread кэши |

Правила physics thread: никаких UObject-геттеров GT (`GetBodyInstance`, `GetOwner()` и т.п. —
только кэш `FPhysicsActorHandle`/массы/raw-указателей, снятый в `BeginPlay`), никакого DrawDebug,
никакого ленивого `NewObject` (конфиги прогреваются `PrimeConfigs()`/`CacheChassisLocalGeometry()`
на game thread). Тело шасси — ТОЛЬКО через чистый Physics-Thread API:
`Proxy->GetPhysicsThreadAPI()` -> `Chaos::FRigidBodyHandle_Internal` (`X/R/V/W/M` + `AddForce/
AddTorque`, силы в кг·см/с² = Н×100; CoM-мир = `X() + R()·CenterOfMass()`).
`FPhysicsCommand::ExecuteRead/Write` ЗАПРЕЩЕНЫ: это GT-only обёртки — на physics thread дают
`Ensure condition failed: IsInGameThreadContext()` и читают позу кузова с лагом 1-2 тика
(фазовый сдвиг якорей контактов -> раскачка пружин).

---

## 3. Классы и ключевые UPROPERTY

### 3.1 `AVehiclePawn`

Корень: `Chassis` (UStaticMeshComponent, `SimulatePhysics = true`, профиль `"Vehicle"`).
В конструкторе: `SetAsyncPhysicsTickEnabled(true)` — включение нативного async-физического тика;
`PrimaryActorTick.TickGroup = TG_PostUpdateWork` — GT-тик пешки (ввод/камера/телеметрия) идёт в
конце кадра, после интерполяции всех визуальных компонентов (якоря телеметрии = визуальные
трансформы).
В `BeginPlay`: масс-оверрайд + `COMNudge`, автопоиск осей (сортировка по локальному X,
спереди назад), расчёт рулевой геометрии: якорь центра поворота (самая задняя невертуемая
ось; если рулятся все — на полспана позади задней рулевой) и пер-осная эффективная база =
расстояние оси до якоря (`WheelBaseCm` = база передней рулевой оси до якоря),
`Powertrain->Initialize + PrimeConfigs` (прогрев конфигов на GT), кэш `FPhysicsActorHandle`
шасси + реальной массы и раздача контекста осям/колёсам (`SetChassisPhysicsContext`).
`AsyncPhysicsTickActor` (physics thread): снимок команд под `FCriticalSection` → рулевая
раздача → powertrain → тормоза → `SimulateAxle` всех осей (см. п. 2) → center-diff sync →
`Buoyancy->SimulateBuoyancy` (плавучесть/течение/гребные колёса, п. 3.6).
Плюс: сглаживание руля и reverse-as-brake на GT, две камеры (Chase / Wheel close-up, клавиша C),
`AutoPossessPlayer = Player0`, runtime-фолбэк инпута без ассетов.
Спавн: AutoPossessPlayer захватывает пешку на месте размещения (GameMode пропускает
SpawnDefaultPawnFor), поэтому при первом possess пешка ОДИН РАЗ переносится в PlayerStart,
выбранный движком (`AGameModeBase::FindPlayerStart` — теги/занятость; фолбэк — первый
`APlayerStart` в уровне): телепорт `ETeleportType::ResetPhysics` (обнуляет скорости кузова),
yaw-only разворот и лифт `SpawnHeightOffsetCm`. Нет PlayerStart — пешка остаётся на месте.

| UPROPERTY | Дефолт | Что настроить в BP |
|---|---|---|
| `Chassis` (меш) | пусто | Задать меш шасси с коллизией |
| `ChassisMassKg` | 3000 | Масса (SetMassOverride — масса меша игнорируется) |
| `CenterOfMassOffset` | (0, 0, −15) см | Ниже для высоких кузовов |
| Оси `UVehicleAxleComponent` ×N | — | Добавить компоненты на позиции осей; порядок и база считаются сами |
| `Buoyancy` (компонент) | создан в C++ | Вода: понтоны/течение/гребные колёса; тюнинг — ассет `UVehicleBuoyancyData` (п. 3.6), transient-дефолты из коробки |
| `SteerSpeedDegPerS` / `SteerReturnSpeedDegPerS` | 120 / 180 | Отзывчивость руля, °/с |
| `ServiceBrakeTorqueNm` / `HandbrakeTorqueNm` | 3000 / 5000 | На колесо, Н·м |
| `WheelCameraAxleIndex` | 0 | Какая ось в close-up камере (следит за левым колесом) |
| `DefaultMappingContext` + 12 InputActions | null | Опционально; иначе runtime-фолбэк (ниже) |
| `bShowDebugTelemetry` | false | F3 в рантайме |
| `bSpawnAtPlayerStart` / `SpawnHeightOffsetCm` | true / 25 | false — не переносить на PlayerStart; лифт над точкой спавна, см |

Клавиши runtime-фолбэка: **W/S** газ (S = назад), **Space** тормоз, **A/D** руль,
**LShift** ручник, **L** понижайка, **K** межосевая блокировка, **J** межколёсная блокировка,
**F3** телеметрия, **C** камера, **F** выход из машины (п. 3.7).

### 3.2 `UVehiclePowertrainComponent`

«Мозг» трансмиссии на **physics thread** (`UpdatePowertrain(dt)` вызывается из
`AsyncPhysicsTickActor` с фиксированным dt; конфиги прогреваются на GT в `PrimeConfigs()`,
DrawDebug-телеметрия — только из GT-тика пешки):
RPM выводится из средней угловой скорости ведущих колёс (`omega × КПП × главная × LOW`,
`FInterpTo`, clamp Idle..Max) → момент из `TorqueCurve` (fallback — синус-арка 150..300 Н·м)
→ авто-КПП (R/1..N, ShiftUp/Down RPM, cooldown; реверс только при WheelRPM < 60;
  порог = жёсткая скорость per gear, т.к. RPM выведен из колёс: 3200 RPM ≈ 45 км/ч на 1-й при r = 62 см)
→ раздатка LOW/HIGH → межосевой дифференциал → раздача по осям с `bDriven = true`:
при `bCenterDiffLocked` поровну, иначе по весу «колёса на землю».

**Трогание с места под нагрузкой (проскальзывающее сцепление / гидротрансформатор).** Включённая
передача R или 1 + газ в сторону передачи (`Throttle01 > 0.05` по сглаженному газу) + медленные
колёса (`WheelDrivenEngineRPM < TargetLaunchRPM = Lerp(1100, 2600, Throttle01)`) = режим трогания
(`bClutchSlipping = true`): `CurrentRPM` НЕ зажимается к холостым 800 от стоящих колёс, а плавно
раскручивается к цели трогания (`FInterpTo` со скоростью `LaunchRevInterpSpeed`) — момент
семплируется из зоны пика кривой. Передача момента на вал идёт с множителем гидротрансформатора:
`ClutchCoupling = Clamp((RPM − 850) / 1400, 0.25, 1)`, `TorqueConverterMult = Lerp(1.6, 1.0, ClutchCoupling)`
(×1.45 в глубоком стопе → ×1.0 при блокировке; вне режима трогания множитель строго 1 — жёсткая цепь).
Как только колёсные RPM догоняют цель трогания, режим гаснет без скачка: и цель оборотов, и
множитель в точке перехода непрерывны. Телеметрия павна показывает `LAUNCH x1.45`; для HUD/BP —
`bClutchSlipping` и `ClutchCoupling` (Transient, BlueprintReadOnly).

**Auto brake hold — мгновенный сброс газом.** Снятие keyed на СЫРОМ вводе (`RawThrottle` — это
команда ПОСЛЕ reverse-as-brake маршрутизации): газ в сторону ВКЛЮЧЁННОЙ передачи (W в D / S в R)
снимает холд в первый же тик нажатия, не дожидаясь сглаженного `CurrentThrottle` (раньше за тики
набора мёртвой зоны холд успевал пере-защёлкиваться, и 3000 Н·м на колесо дрались со стартом
в гору). Ветка зацепления защищена тем же гейтом (`!bThrottleTowardGear`): откат назад ~1 км/ч
(колёса < 10 RPM) под нажатым газом холд больше не поднимает. Газ ПРОТИВ передачи холд не снимает —
на уклоне машина стоит до завершения смены направления R<->D. В `AVehiclePawn::PublishControlCommands`
reverse-as-brake получил гейт по включённой передаче (снапшот `Powertrain->CurrentGear`): газ в
сторону включённой передачи остаётся ТЯГОЙ даже против небольшого остаточного качения (откат в D
+ W = старт в гору, а не тормоз), газ против передачи — как раньше, рабочий тормоз до почти полной
остановки.

| UPROPERTY | Значение по умолчанию | Примечание |
|---|---|---|
| `EngineConfig` (`UVehicleEngineData`) | null → transient-фолбэк | Idle 800 / Max 6500 RPM, `TorqueCurve` (X=RPM, Y=Н·м), торможение двигателем 80 Н·м, RPMInterp 6, throttle interp 12 |
| `TransmissionConfig` (`UVehicleTransmissionData`) | null → transient-фолбэк | GearRatios {3.8, 2.4, 1.6, 1.15, 0.9}, Reverse 3.2, bAutoGearbox true, ShiftUp 3200 / ShiftDown 1800 (1→2 ≈ 45 км/ч при r=62 см), cooldown 0.6 c, FinalDrive 4.4, LOW ×2.7, КПД 0.85 |
| `LaunchTargetRPMMin` / `LaunchTargetRPMMax` | 1100 / 2600 RPM | Цель оборотов при трогании: `Lerp(Min, Max, Throttle)` (Vehicle\|Powertrain\|Launch) |
| `LaunchRevInterpSpeed` | 4 | Скорость раскрутки `CurrentRPM` к цели трогания, 1/с |
| `ClutchCouplingStartRPM` / `ClutchCouplingSpanRPM` | 850 / 1400 RPM | Рампа сцепления: `Clamp((RPM − 850) / 1400, 0.25, 1)` |
| `ClutchCouplingMin` | 0.25 | Пол сцепления в глубоком стопе (минимальная доля передаваемого момента) |
| `TorqueConverterStallMult` | 1.6 | Множитель момента гидротрансформатора в стопе → ×1.0 при блокировке |
| `bClutchSlipping` / `ClutchCoupling` (state) | false / 0 | Активный режим трогания / текущее сцепление 0..1 (Transient, BlueprintReadOnly) |
| `SetNeutral(bool)` / `bNeutralGear` (state) | false | Нейтраль «водитель вышел» (F-цикл, п. 3.7): тяга 0 на все оси, мотор на холостых без launch-slip, шифты заморожены (Transient, BlueprintReadOnly) |

### 3.3 `UVehicleAxleComponent`

Пара колёс создаётся как subobject'и и ставятся на ±`TrackWidthCm`/2 (**лево = −Y**;
перестановка на BeginPlay и в `PostEditChangeProperty`).
В `BeginPlay` (**до** `Super::BeginPlay()`) ось раздаёт обоим колёсам единую симметричную
конфигурацию: `WheelData` + `TireMeshOverride` + настройки свипа (`SweepChannel`,
`bSweepComplex`) → `Wheel::SetAxleConfiguration()`.
Единый меш шины смоделирован лицевой стороной наружу в одну сторону, поэтому правому колесу
ось дополнительно выставляет зеркальный разворот (`Wheel::SetTireMeshMirrored`, 180° вокруг
собственной вертикальной оси меша, переключатель `bMirrorRightTireMesh`; только визуал —
физика, спин и камбер не затронуты).
Править колесо напрямую нельзя: его `WheelConfig`/`TireMeshOverride`/`SweepChannel`/
`bSweepComplex` — read-only (`VisibleAnywhere`, `Transient`), источник истины — ось. Свойства колёс **не мутируются**
в `PostEditChangeProperty`/`OnRegister` (иначе `ensure` из панели Details).
Функции: Ackermann-раздача углов (`AckermannFactor`, геометрия от TrackWidth + WheelBase,
где WheelBase оси = её расстояние до якоря центра поворота, задаваемое пешкой; при 2+
рулевых осях пешка раздаёт НОРМАЛИЗОВАННУЮ команду -1..1 и каждая ось умножает её на
свой `MaxSteerAngleDeg` — все оси достигают полного выворота одновременно), связь
подвески `AxleDependency` (0 — независимая, 0.1–0.4 — антироллбар,
0.8–1.0 — жёсткий балочный мост), `AntiRollBarStiffnessNPerCm`,
блокировка межколёсного `bAxleDiffLocked` (жёсткое выравнивание ω к общему среднему
(L+R)/2; момент L/R всегда 50/50; включается клавишей **J** на пешке — снапшот команд →
`SetAxleDiffLocked` на каждую ось),
пересылка drive/brake/steer колёсам.

| UPROPERTY | Дефолт | Примечание |
|---|---|---|
| Позиция компонента по X | — | Задаёт позицию оси; рулевая геометрия (якорь центра поворота + пер-осная база до якоря) считается сама |
| `WheelData` (`UVehicleWheelData`) | null → shared defaults | Единый ассет тюнинга для **обоих** колёс оси (push в BeginPlay); null = оба колеса на общих transient-дефолтах |
| `TireMeshOverride` | null | Единый визуальный меш шины для обоих колёс (**без него колёса невидимы**) |
| `bMirrorRightTireMesh` | true | Разворот меша **правого** колеса на 180° по вертикали (лицевая сторона наружу на обеих сторонах); выключить для бок-симметричного меша |
| `SweepChannel` | **ECC_Visibility** | Канал свипа подвески, единый для **обоих** колёс оси (земля должна блокировать канал); на колесе — read-only зеркало |
| `bSweepComplex` | true | Per-poly свип для **обоих** колёс оси; на колесе — read-only зеркало |
| `TrackWidthCm` | 160 | Колея, колёса переставляются автоматически |
| `MaxSteerAngleDeg` | **0** | 0 = ось не рулевая! Для передних осей задать 30–45 |
| `AckermannFactor` | 0.6 | 0 = параллельно, 1 = чистый Ackermann |
| `AxleDependency` | 0.2 | Режим подвески оси |
| `AntiRollBarStiffnessNPerCm` | 1200 | Н на см разницы сжатия L/R |
| `bDriven` | true | Получает момент от раздатки |
| `bHandbrakeAxle` | false | Обычно задние оси |
| `bAxleDiffLocked` | false | Межколёсная блокировка — клавиша **J** (на пешке; снапшот команд → `SetAxleDiffLocked`). **K** блокирует **межосевой** в Powertrain — это другое |

### 3.4 `UVehicleWheelComponent`

Свип вместо рейкаста (`FPhysicsInterface::GeomSweepSingle` на physics thread, Sphere/Capsule)
→ кэш контакта против ПОЗЫ ТЕКУЩЕГО async-тика.
В физическом тике (фиксированные 60 Гц, после свипа по текущей позе): Hooke
`F = −k·x − c·v` + bump-stop (только толкает, ≥ 0) с неявным знаменателем устойчивости
`Denominator = 1 + (c·dt + k·dt²) / (m·100)` (при dt = 1/60 с и дефолтном тюнинге ≈ 1.0002 —
страховка от агрессивных пружин/демпферов),
продольная сила (drive − brake − rolling resistance) с клампом по кругу трения
`SurfaceFriction × LongitudinalGripScale × NormalLoad` (friction из `UPhysicalMaterial` под
пятном контакта, множители сцепления — тюнинг `UVehicleWheelData`; продольная и боковая оси
шин имеют НЕЗАВИСИМЫЕ шкалы `LongitudinalGripScale` / `LateralGripScale`, обе клампятся
0.1–3.0 в ассете).
Рабочий тормоз проходит мини-ABS: кламп до
`BrakeABSGripUsage × μ × LongitudinalGripScale × Load × R`, пока колесо
катится по земле — пятно контакта не насыщается, колёса крутятся точно с землёй до полной
остановки; ручник и auto-hold идут отдельным каналом БЕЗ клампа (блокировка по дизайну).
Интеграция ω (WheelInertia) с двумя режимами контакта:
- **STICK** (спрос в пределах круга трения): при |слипе| ≤ 3 рад/с ω = rolling speed **точно**
  (меш синхронен кузову, в т.ч. при торможении до нуля), при большом слипе — быстрый
  interp (rate 40, сходимость 1–2 кадра: приземление, сброс газа после буксования);
- **SLIDE** (круг насыщен: грязь, ручник): свободная интеграция + мягкое сцепление rate 12 —
  пробуксовка/блокировка сохраняются (точка расширения под слип-кривую);
- **В воздухе / без нагрузки** (нет реакции грунта): свободное вращение ограничено потолком
  `MaxFreeSpinWheelRPM` (дефолт 1650 RPM колеса ≈ красная линия через высшую передачу) —
  рев-лимитер по знаку; без него момент газа разгонял ω бесконечно (RPM в powertrain клампится,
  а ω колеса — нет). 0 = без потолка. Стоящие на земле нагруженные колёса не затрагиваются.
  Стоящий «убийца спина» (`WheelOmega *= Exp(-15·dt)`) действует ТОЛЬКО на колесо НА ЗЕМЛЕ под
  нагрузкой с отпущенным газом (|Throttle| < 0.01): в воздухе скорость поверхности = 0, поэтому
  без гейтов затухание замораживало вывешенное колесо при нажатом газе. Теперь под газом колесо
  свободно раскручивается интеграцией drive-момента до потолка `MaxFreeSpinWheelRPM`, а открытый
  межосевой дифференциал держит преднатяг 0.25 (`OpenDiffAirborneAxleTorqueWeight`) — нулевой
  момент на вывешенную ось невозможен.
Боковое сцепление = два режима с плавным блендом (полоса 40 см/с над порогом, без ступеней силы
на границе — нет «пинка» при переезде порога):
- **Stick-якорь покоя** (`LateralStickSpeedCmPerS` = 60 см/с по ПОЛНОЙ горизонтальной скорости):
  вязкий демпфер не создаёт СТАТИЧЕСКОЙ силы трения — стоящая поперёк уклона (90° к линии ската)
  машина сползала боком (~0.6 км/ч). Пока колесо на земле, под нагрузкой и почти стоит, точка
  контакта «примораживается» к миру (`LateralStickAnchorWorld`: первый тик покоя — пин; в движении
  якорь плавно догоняет контакт, VInterpTo rate 15; флаг сбрасывается в воздухе / без нагрузки
  и в `ResetDamperDelta`). Смещение пятна от якоря вдоль RightWorld даёт восстанавливающую силу
  щётки протектора `F = −k_stick·x − c_stick·v_lateral` (дефолты 300 Н/см и 40 Н/(см/с) — мягкие:
  ω·dt ≈ 0.15 при dt = 1/60 с, те же dt-клампы и неявный знаменатель, что у пружины подвески —
  якорь не вибрирует на стоячей машине);
- **Честный срыв по грунту**: потолок удержания `μ·LateralGripScale·NormalLoad` (μ = `Friction` из PhysicalMaterial
  под пятном). Если спрос упёрся в потолок (лёд, слишком крутой косогор), якорь подтягивается за
  колесом на величину превышения (излишек силы → см по жёсткости, клампится текущим смещением —
  якорь не перескакивает через контакт): сцепление деградирует до кинетического потолка, машина
  плавно сползает; на сухом грунте стоит как вкопанная (равновесное смещение якоря =
  скатывающая сила / k_stick, движения нет). Общий бюджет по-прежнему делит круг трения
  с продольной силой.
Выше порога — чисто вязкая боковая модель (`LateralGripSpeedCmPerS` = 100 см/с).
Визуал: `TireMesh` (NoCollision) на дуге качания — вылет нарастает квадратично от сжатия,
насыщается на полном ходу `TravelLengthCm`, величина жёстко ограничена `SwingArmArcMaxForwardCm`
(0 = дуга выключена). `ArmLayout` задаёт плоскость дуги и смысл знака:
`Longitudinal` — вдоль кузова (X; «+» = шарнир впереди колеса, «−» = позади);
`Transverse` — поперёк кузова (Y; «+» = шарнир со стороны центральной линии, «−» = наружу;
внутреннее направление зеркалится автоматически: +Y на левом, −Y на правом колесе)
+ camber при сжатии;
угол спина интегрируется В ФИЗИЧЕСКОМ ТИКЕ (physics thread), тик только читает;
правая сторона получает разворот меша на 180° вокруг вертикали (`bMirrorRightTireMesh` на оси;
зеркальный кватернион — **внутренний** множитель после Steer x Camber x Spin, так что
направление вращения и крен остаются идентичными левой стороне).

Защита от «взрыва» физики при async-тике (пауза/Alt+Tab/низкий FPS более НЕ растягивают шаг
солвера — dt всегда 1/60 c; остались три уровня страховки):

1. **Нативный async physics tick** (Project Settings → Tick Physics Async = True,
   Async Fixed Time Step Size = 0.016667, Substepping = False): `AVehiclePawn::AsyncPhysicsTickActor`
   получает СТРОГО фиксированный dt — старые гварды фоновых кадров (устаревшие якоря контактов,
   `bBackgroundFrame`) не нужны: свип выполняется в том же тике, что и силы, по той же позе.
2. **dt-клампы устойчивости в `Wheel::SimulateSuspension`** (страховка на случай нестандартного
   шага): `SafeDt = clamp(dt, 1/240, 1/30)`; `c_eff <= 0.9·2·m/(100·dt)`, бюджет
   `k_пружина+bump <= max(m·(1.8/dt)²/100, k_floor)` (m = доля массы шасси на колесо,
   `Axle::SetSprungMassPerWheelKg`). **`k_floor = 2·m·g/Travel`** — пружина не смягчается ниже
   статически необходимой, иначе шасси проседает на землю и коллизия начинает бороться
   с подвеской. При dt = 1/60 c клампы — no-op. Тормозной момент не переламывает знак omega за тик.
   Плюс неявный знаменатель `1 + (c·dt + k·dt²)/(m·100)` на силу стойки.
3. **Потолок вертикальной силы одного колеса** (пружина + демпфер + бамп-стоп):
   3.5 g доли массы шасси = `3.5 * ChassisMassKg * 980 / TotalWheels` (нативные кг·см/с²;
   кэш `Axle::HardVerticalForceCapN`, `ComputeHardForceCap` на BeginPlay) — в `SimulateAxle`
   `min` с настраиваемым `MaxSuspensionForceN`; тем же потолком ограничена и сила
   AxleDependency-связи (антироллбар / балка).

Телеметрия частоты физики: раз в секунду `LogTemp: Warning: [ROVER] phys: frameDt=... asyncTicks=...
dt=min..max speed=... omega=... grounded=... maxLoad=... Z=...` — истина о фиксированном шаге
(asyncTicks ≈ 60 и dt == 0.0167 константа = здоровый async-тик; отклонения — проблема конфига,
а не привязки к FPS).

| UPROPERTY | Дефолт | Примечание |
|---|---|---|
| `WheelConfig` (`UVehicleWheelData`) | null | **Read-only, `Transient`** — приходит с оси (`Axle::WheelData`, push в BeginPlay); null → общие transient-дефолты |
| `SweepChannel` | **ECC_Visibility** | **Read-only, `Transient`** — приходит с оси (`Axle::SweepChannel`); земля должна блокировать канал |
| `bSweepComplex` | true | **Read-only, `Transient`** — приходит с оси (`Axle::bSweepComplex`); per-poly свип |
| `TireMeshOverride` | null | **Read-only** — меш шины задаётся на оси (`Axle::TireMeshOverride`), применяется в `SetAxleConfiguration` |

`UVehicleWheelData` (подвеска / свип / шина / визуал):

| Параметр | Дефолт | Параметр | Дефолт |
|---|---|---|---|
| `RestLengthCm` | 50 | `SpringRateNPerCm` | 700 |
| `TravelLengthCm` | 35 | `DamperRateNPerCmPerS` | 70 |
| `BumpStopStiffnessNPerCm` | 200 | `SweepShape` | Capsule |
| `SweepRadiusCm` | 62 | `CapsuleHalfHeightCm` | 62 |
| `WheelRadiusCm` | 62 | `WheelInertia` | 1.5 кг·м² |
| `RollingResistanceCoeff` | 0.015 | `RollingResistanceCurve` | null (константа 1) |
| `LongitudinalGripScale` (тяга/тормоз + ABS-кап) | 1.0 (кламп 0.1–3.0) | `LateralGripScale` (боковое + срыв якоря) | 1.0 (кламп 0.1–3.0) |
| `LateralGripSpeedCmPerS` | 100 | `bServiceBrakeABS` | true (ABS 0.9·μ) |
| `LateralStickSpeedCmPerS` (порог покоя) | 60 | `StickStiffnessNPerCm` | 300 Н/см |
| `StickDampingNPerCmPerS` | 40 Н/(см/с) | срыв: потолок `μ·Load`, якорь ползёт за колесом | — |
| `ArmLayout` | Longitudinal | `SwingArmArcMaxForwardCm` | 4 |
| знак дуги: «+» = шарнир вперёд/внутрь, «−» = назад/наружу | — | `CamberAtFullTravelDeg` | 8 |
| `MaxFreeSpinWheelRPM` (в воздухе) | 1650 | 0 = без ограничения |

### 3.5 `AVehicleWaterBody`

Прямоугольная водная зона (секция реки, пятачок озера, столб водопада). Корень
`WaterVolume` (UBoxComponent, **QueryOnly**, все каналы Ignore — физику транспорта не
блокирует, контактов не создаёт), опциональный `WaterSurfaceMesh` (NoCollision, любой
полупрозрачный меш зеркала). **Верхняя грань бокса = зеркало воды**: поворот/наклон актора
наклоняет зеркало и несёт локальный вектор течения с собой (секция вдоль русла, уклон реки,
`LocalFlowVelocityCmPerSec.Z < 0` — нисходящий поток водопада).

GT-тик зоны (и `BeginPlay`, и редакторские хуки) кэширует POD-снапшот {трансформ,
half-extent, плотность, течение} под `FCriticalSection`; физический поток вызывает
`SampleWaterAt(...) const`, который читает ТОЛЬКО снапшот (никаких UObject-трансформов):
2D-проверка X/Y попадания в границы, глубина = расстояние ниже верхней грани вдоль оси
наклонённого бокса. Движущиеся/приаттаченные зоны просто работают — снапшот обновляется
каждый GT-кадр.

| UPROPERTY | Дефолт | Примечание |
|---|---|---|
| `WaterDensityKgPerM3` | 1000 | кг/м³ (морская ~1030) |
| `LocalFlowVelocityCmPerSec` | (300, 0, 0) | Течение в ЛОКАЛЬНЫХ осях актора, см/с |
| `bWaterEnabled` | true | Выключенная зона = сухо во всех точках |
| Box extent `WaterVolume` | 2×(500, 500, 100) | Размерить под секцию русла |

Список зон пешка собирает сама: `AVehiclePawn::RefreshWaterBodies` (GT: `BeginPlay` + 1 Гц в
`Tick`) — заспавненные в рантайме `AVehicleWaterBody` подхватываются в течение секунды.

### 3.6 `UVehicleBuoyancyComponent` + `UVehicleBuoyancyData`

Компонент на пешке (создан в C++): герметичный кузов-лодка. `SimulateBuoyancy(dt, PTBody,
WorldWaterBodies, Axles)` — physics thread, шаг 6 async-тика (после осей и center-diff —
видит свежие кэши свипов и финальные omega колёс):

1. **Понтоны**: для каждой точки `PontoonLocalOffsets` (по умолчанию 8: X = ±240/±80,
   Y = ±110, Z = −35) — опрос всех зон, побеждает МАКСИМАЛЬНАЯ глубина (бесшовный стык
   каскадных секций). `Submerged01 = DepthCm / (2·PontoonRadiusCm)` (кламп 0..1) → Архимед
   `F = ρ·g·(V_total/N)·s01` вдоль нормали зеркала В ТОЧКУ ПОНТОНА (`AddForceAtPosition` =
   `AddForce` + `AddTorque`, кг·см/с²). 5.2 м³ × 1000 кг/м³ ≈ 51 кН подъёма при полном
   погружении против ~31 кН веса (3200 кг) — уверенная посадка на воду (равновесие ≈ 61%
   погружения понтонов).
2. **Линейный drag против течения** (НЕЯВНАЯ интеграция): `c = WaterLinearDrag ·
   m_воды_понтона`, `v = PointVel − FlowVel` (см/с → м/с ×0.01 ровно один раз),
   `F = −c·v / (1 + c·dt/m_кузова)` — течение сносит вездеход вбок и вниз по руслу; дрейфующая
   лодка сходится к скорости воды. Знаменатель гарантирует: прирост скорости за шаг
   `v·m/(m + c·dt)` не пересекает ноль — drag не может обратить скорость корпуса за один шаг
   (первое касание воды с разгона тормозит, но не отбрасывает назад; явный dt-кламп не нужен).
   Вертикальный (мировой Z) термин — широкое плоское дно: `c_Z = 1200 · WaterVerticalDampingScale
   · Submerged01` Н на м/с на понтон (ослабленная база: плюх с берега глубоко клюёт носом и
   делает 1–2 тяжёлых колебания на ватерлинии — «эффект мёда» убран), та же НЕЯВНАЯ интеграция —
   вертикальная скорость за шаг не обращается.
3. **Угловой drag** (НЕЯВНАЯ интеграция): `c = WaterAngularDrag · I_вовлечённой_воды` (оценка
   инерции = масса воды × средний квадрат радиуса понтонов), `T = −c·ω / (1 + c·dt/I)` — не
   обращает спин за шаг без явных клампов.
4. **Гребной эффект колёс**: нижняя кромка шины ниже зеркала (`SampleWaterAt(центр − R·Z)`)
   + `omega ≠ 0` → тяга вдоль `PaddleDir` — ПРОЕКЦИИ `WheelForwardWorld` на плоскость зеркала
   (`WheelForward − Normal·Dot(WheelForward, Normal)`; рулевая ось из кэша свипа ЭТОГО же тика;
   вырожденная проекция → колесо пропускается) — гребля толкает корпус ПО воде, не подбрасывая
   вверх: `F = clamp(±MaxPaddleForcePerWheelN)(WheelPaddleThrustScale · s01_колеса ·
   ρ·(π/6)·(2R)³ · slip_м/с)`, slip = `(omega·R − Dot(RelWaterVel, PaddleDir))/100` (см/с →
   м/с ровно один раз). Вязкая (линейная по slip) модель с жёстким потолком 1200 Н/колесо
   (8 колёс ≈ 9.6 кН — реальные 10–14 км/ч на воде у 3.2 т, а не торпеда); прикладывается В
   ЦЕНТР КОЛЕСА (рычаг клюёт носом при газе). `WheelPaddleThrustScale` 0 = выключить греблю.
   Центр/forward колеса — PT-геттеры `Wheel->GetWheelCenterWorldThisTick()` /
   `GetForwardWorldThisTick()` / `GetWheelRadiusCm()`.

Конфиг `UVehicleBuoyancyData` (PrimaryDataAsset; ассет или GC-safe transient-дефолты, прогрев
`PrimeConfigs()` в `BeginPlay` — физический поток читает только готовые данные):

| Параметр | Дефолт | Примечание |
|---|---|---|
| `PontoonLocalOffsets` | 8 точек (см. выше) | Понтоны днища, chassis-local, см (cpp-ctor) |
| `PontoonRadiusCm` | 45 | Радиус понтона: `s01 = Depth / (2R)` |
| `TotalDisplacedVolumeM3` | 5.2 | Водоизмещение герметичного кузова, м³ |
| `WaterLinearDrag` | 1.8 | 1/с, линейный drag против течения (НЕЯВНАЯ интеграция) |
| `WaterVerticalDampingScale` | 1.0 | Множитель вертикального демпфирования входа в воду: база 1200 Н/(м/с) на понтон, кламп 0.1–5.0 |
| `WaterAngularDrag` | 2.5 | 1/с, угловой drag корпуса (НЕЯВНАЯ интеграция) |
| `WheelPaddleThrustScale` | 1.0 | 0 = гребной эффект выключен |
| `MaxPaddleForcePerWheelN` | 1200 | Н, жёсткий потолок гребной тяги одного колеса (8 колёс ≈ 9.6 кН) |

Телеметрия (F3): сферы понтонов от интерполированного трансформа кузова — **синие** над
водой, **циан** под водой + **зелёная** стрелка выталкивающей силы; над кузовом строка
`BUOYANCY IN WATER hull 37% submerged`. Для HUD/BP — `bIsInWater` и `HullSubmergedPercent`
(Transient, BlueprintReadOnly, POD-мирроры physics thread).

### 3.7 `ARoverCharacter` — пешком и клавиша **F** (посадка/высадка)

Пешка от 3-го лица (`ACharacter`): `CameraBoom` (`TargetArmLength = 350`, `bUsePawnControlRotation`)
+ `FollowCamera`. Тела под капсулой нет (скелет-мешей в проекте нет, `Content/` из кода не пишется) —
видимая подставка: статический куб движка `/Engine/BasicShapes/Cube` (NoCollision, масштаб под
капсулу 34/88). Раскладка персонажа — тот же runtime-фолбэк Enhanced Input, что и на пешке
(инпут-ассеты можно не создавать; контексты пешки и персонажа независимы: клавиша бьётся в экшен
только того актора, которым владеет PC).

| UPROPERTY | Дефолт | Примечание |
|---|---|---|
| `EnterRangeHorizontalCm` / `EnterRangeVerticalCm` | 550 / 350 | Зона посадки: `Dist2D ≤ 550` И `|dZ| ≤ 350` — посадка с кромки берега к вездеходу в воде или чуть выше по склону (вертикаль не уменьшает радиус) |
| `MouseLookSensitivity` | 0.25 | °/пиксель мыши (`AddControllerYaw/Pitch`) |
| `MoveForwardAction` / `MoveRightAction` / `LookAction` / `JumpAction` / `InteractAction` / `RecallAction` | null | Опционально; иначе runtime-фолбэк: **W/S** вперёд, **A/D** стрейф (негативы), мышь, **Space** прыжок, **F** посадка, **R** recall |

В `Tick` персонаж ищет ближайший **свободный** `AVehiclePawn` (`HasDriver()` = `Controller != nullptr`)
в зоне посадки (`Dist2D ≤ EnterRangeHorizontalCm` И `|dZ| ≤ EnterRangeVerticalCm`) и вешает над
кузовом `DrawDebugString` `"Press [F] to Enter Vehicle"` (+220 см, TestBaseActor = nullptr,
Duration = 0 — по общему соглашению телеметрии). **F** → `Vehicle->EnterVehicle(this)`.

**Recall (страховка от софтлока):** если в зоне посадки машин нет, но свободный `AVehiclePawn`
на уровне есть (брошенную машину укатило/унесло течение), над игроком появляется подсказка
`"Press [R] to Recall to Vehicle"`, клавиша **R** (или повторное **F** вне зоны) мгновенно
возвращает игрока в ближайший свободный вездеход (`RecallToNearestVehicle` → `EnterVehicle`,
стейдженый обмен владением срабатывает в том же кадре).

**Цикл по F:**

- **Выход** (`AVehiclePawn::ExitVehicle`, биндинг **F** на пешке, `InteractAction`):
  1. Безопасная точка (`FindSafeExitLocation`): слева от кузова
     `GetActorLocation() − Right · ExitSideOffsetCm (230) + Z ExitLiftCm (90)`; Right —
     **горизонтальная** ось кузова (не заваливается на склонах). Короткий свип капсулы персонажа
     (размер — из CDO `DriverCharacterClass`, фолбэк 34/88) по каналу `ECC_Pawn` от центра кузова
     к точке (сама пешка игнорируется) — занято скалой: та же проверка **справа**; обе стороны
     заняты — выход всё равно слева (депенетрация movement-компонента). Тюнинг: `ExitSideOffsetCm`,
     `ExitLiftCm` (Vehicle|Driver).
  2. Персонаж спавнится **один раз** (`DriverCharacterClass`, дефолт `ARoverCharacter::StaticClass()`,
     `AdjustIfPossibleButAlwaysSpawn`) и дальше переиспользуется (`CachedDriverCharacter`,
     UPROPERTY(Transient)): включаются видимость/коллизия/тик, телепорт `ETeleportType::ResetPhysics`
     в точку выхода, yaw = yaw кузова.
  3. Машина паркуется: `ThrottleInput/BrakeInput/RawSteeringInput = 0`, `bHandbrakeActive = true`
     (стояночный через снапшот команд на ручниковые оси), `Powertrain->SetNeutral(true)`; затем
     `PC->Possess(Driver)` + `SetViewTarget(Driver)`. Беспилотный павн продолжает GT-тик и публикует
     замороженный нулевой снапшот с ручником — никуда не уедет.

      **Жёсткая парковка без водителя** (`bDriverlessParkLock` = `Controller == nullptr`, GT-зеркало
      → флаг `bParkedNoDriver` в снапшоте команд): и GT (`PublishControlCommands`), и физический
      поток (`AsyncPhysicsTickActor`) форсируют газ = 0, рабочий тормоз = 1 и стояночный момент на
      ВСЕ 8 колёс (в обход `bHandbrakeAxle`) — брошенная на склоне берега машина стоит намертво и
      не укатывается в воду.

Выход заблокирован ТОЛЬКО когда вездеход реально плывёт: `IsExitBlockedByWater()` = `bIsInWater`
И ни одно колесо не касается грунта (`Wheel::IsGrounded()`). Мелководье/брод у берега (колёса на
дне) — выход и повторная посадка свободны; блокируется только плавающий без грунта корпус.


- **Посадка** (`AVehiclePawn::EnterVehicle`): персонаж прячется (`SetActorHiddenInGame(true)`,
  `SetActorEnableCollision(false)`, `SetActorTickEnabled(false)`) и кэшируется; орбита камеры
  сбрасывается; `Powertrain->SetNeutral(false)`, `bHandbrakeActive = false` (снятие принудительной
  блокировки) → `PC->Possess(vehicle)`.

Нейтраль — game-thread одиночный bool (`bNeutralGear`), тот же «atomic-enough» контракт, что у
`bLowRange`/`bCenterDiffLocked`: в `UpdateGearing` шифты/auto-hold заморожены, в `UpdateEngineRPM`
мотор отвязан от колёс (цель — IdleRPM, `bClutchSlipping = false`, момент 0), в
`DistributeDriveTorque` тяга на все оси = 0, плюс газ форсируется в ноль в `UpdatePowertrain`.
Телеметрия показывает `Gear N`. Для HUD/BP: `HasDriver()`, `GetParkedDriverCharacter()` (пешка),
`bNeutralGear` (powertrain).

---

## 4. Дефолты из коробки (`VehicleConfigData`)

Сам `VehicleConfigData.cpp` задаёт один параметр, остальное — инициализаторы заголовка:

| Ассет | Значения |
|---|---|
| **Transmission** (cpp-ctor) | `GearRatios = {3.8, 2.4, 1.6, 1.15, 0.9}` |
| **Transmission** (h) | Reverse 3.2, `bAutoGearbox = true`, ShiftUp 3200 / ShiftDown 1800 RPM (1→2 ≈ 45 км/ч при r=62 см), cooldown 0.6 c, FinalDrive 4.4, LowRange ×2.7, КПД 0.85 |
| **Engine** | Idle 800 / Max 6500 RPM, RPMInterp 6, `TorqueCurve = null`, торможение двигателем 80 Н·м, throttle interp 12 |
| **Wheel** | Rest 50 / Travel 35 см, Spring 700 Н/см, Damper 70 Н/(см/с), BumpStop 200, Capsule 62/62 см, R колеса 62 см, инерция 1.5, Crr 0.015, LongitudinalGripScale 1.0 / LateralGripScale 1.0, боковой grip 100 см/с, stick-якорь покоя: порог 60 см/с, 300 Н/см / 40 Н/(см/с), дуга ≤ 4 см (`SwingArmArcMaxForwardCm`, `ArmLayout` = Longitudinal, «+» = шарнир вперёд), Camber 8°, ABS вкл 0.9·μ, free-spin потолок 1650 RPM |
| **Buoyancy** (cpp-ctor + h) | `PontoonLocalOffsets` = 8 точек (X ±240/±80, Y ±110, Z −35), R понтона 45 см, `TotalDisplacedVolumeM3` 5.2, LinearDrag 1.8, AngularDrag 2.5, Paddle 1.0, `MaxPaddleForcePerWheelN` 1200 Н |

Прочие дефолты кода: масса 3000 кг, COM −15 см, колея 160 см, AxleDependency 0.2,
ARB 1200, тормоз 3000 / ручник 5000 Н·м, руль 120/180 °/с, boom камеры 800 см.

---

## 5. Чек-лист первого запуска PIE

1. **Машина не рулится**: у всех осей `MaxSteerAngleDeg = 0`. Задать > 0 минимум передней оси.
2. **Кривая момента пустая** — работает fallback-арка (150 → ~300 → 150 Н·м синусом между
   Idle и Max). Едет, но для тюнинга назначить `TorqueCurve`.
3. **Статический прогиб ≈ 5.3 см** (3000 кг / 8 колёс ≈ 3680 Н на колесо ÷ 700 Н/см):
   мягкая подвеска с запасом до полного хода 35 см. Для грузового характера поднимать
   `SpringRateNPerCm` (1000–2000), для комфорта — снижать.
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
11. **КПП «не переключает»**: пороги `ShiftUpRPM/ShiftDownRPM` — это жёсткие скорости
    (RPM выведен из колёс): 3200/1800 → 1→2 ≈ 45, 2→3 ≈ 71, 3→4 ≈ 106, 4→5 ≈ 148 км/ч,
    дауншифт 2→1 ≈ 40 км/ч. Ассет `DA_RoverTransmission` ПЕРЕКРЫВАЕТ дефолты кода: если в нём
    остались 5400/1900, апшифт на 1-й наступит только на ~76 км/ч — в коротком заезде выглядит
    как «КПП не работает». Гистерезис: `ShiftDownRPM` держать ниже `ShiftUpRPM × 0.63`
    (шаг 3.8→2.4), иначе коробка мигает между двумя передачами. Каждая смена пишет
    `[ROVER] gearbox: ...` в Output Log.
12. **Сползание боком на косогоре**: стоящая поперёк уклона машина держится stick-якорем покоя
    (порог `LateralStickSpeedCmPerS` = 60 см/с, жёсткость 300 Н/см, демпфер 40 Н/(см/с)).
    На льду / крутяке потолок `μ·LateralGripScale·Load` честно срывается — якорь ползёт за колесом, телеметрия
    колеса покажет `+anchor X.Xcm` и режим SLIDE при срыве. `StickStiffnessNPerCm = 0`
    отключает статику (останется чистая вязкость — ползучесть вернётся).
13. **Старт в крутой подъём**: газ в пол на R/1 при медленных колёсах включает режим трогания —
    мотор раскручивается к цели `Lerp(1100, 2600, Throttle)` RPM (телеметрия `LAUNCH x1.xx`),
    гидротрансформатор добавляет до ×1.6 момента. Auto brake hold снимается сырым газом в сторону
    включённой передачи с первого тика (откат ~1 км/ч старту не мешает: reverse-as-brake пропускает
    газ в сторону включённой передачи как ТЯГУ, а не тормоз; холд под газом не пере-защёлкивается).
14. **Вода**: расставить `AVehicleWaterBody` (верхняя грань бокса = зеркало; перекрывающиеся
    каскадные секции стыкуются бесшовно — побеждает максимальная глубина), меш зеркала —
    опция. 5.2 м³ водоизмещения против ~3.2 т массы; `TotalDisplacedVolumeM3` меньше — осадка
    глубже. Течение задаётся в ЛОКАЛЬНЫХ осях зоны (поворот секции вдоль русла, наклон по
    уклону, Z<0 — водопад). На плаву подвеска теряет грунт — колёса свободно крутятся.
15. **Гребля на колёсах**: опущенные в воду вращающиеся колёса толкают корпус вдоль своей
    рулевой оси (`WheelPaddleThrustScale`) — в воде рулим выворотом колёс и газом, как на
    гребном колесе. `WheelPaddleThrustScale = 0` — чистая баржа без гребли. В брод по колёса
    тяга добавляется к обычному сцеплению с грунтом (буксующие в воде колёса помогают).
16. **Выход/посадка по F** (п. 3.7): первый выход спавнит `ARoverCharacter` слева от кузова
    (право — если слева занято, свип по `ECC_Pawn`), повторные — переиспользуют скрытого персонажа.
    Без водителя машина стоит на нейтрали + жёсткой парковке (газ 0, рабочий + стояночный тормоз
    на все 8 колёс, `bParkedNoDriver`), газ не отвечает. Подсказка `Press [F] to Enter Vehicle`
    видна при `Dist2D ≤ 550` см И `|dZ| ≤ 350` см; занятая машина подсказку и посадку игнорирует.
    Нет машины в зоне, но она есть на уровне — `Press [R] to Recall to Vehicle`: **R** или
    повторный **F** мгновенно возвращает игрока в ближайший свободный вездеход (страховка от
    софтлока у воды). Выход запрещён ТОЛЬКО когда вездеход плывёт (`bIsInWater` И 0 колёс на
    грунте); мелководье у берега — выход/посадка свободны.

---

## 6. Отладка / телеметрия

Один флаг на всю машину — `bShowDebugTelemetry` (или F3 в рантайме):
- Pawn: строка Speed / Wheels grounded / RPM / Gear / Range / CenterDiff / AxleLock над кузовом
  (в режиме трогания под нагрузкой добавляется `LAUNCH x?.??` — множитель гидротрансформатора);
- Axle: линия между точками контакта L/R + steer/dependency/diff-lock (cyan = open, yellow = locked);
- Wheel: линия хардпоинт→контакт (green = grounded, red = airborne), сфера контакта,
  compression % / load N / omega / slip рад/с / stick|SLIDE; при активном stick-якоре покоя —
  жёлтая линия контакт→якорь + сфера якоря и `+anchor X.Xcm` (боковое смещение, см) в тексте;
- Buoyancy: сферы понтонов от интерполированного кузова (синие над водой, циан под водой),
  зелёная стрелка выталкивающей силы у каждого погружённого понтона и строка
  `BUOYANCY IN WATER hull 37% submerged` над кузовом.

Вся debug-геометрия (линии, сферы, оси координат) рисуется с
`DepthPriority = SDPG_Foreground` — **depth-тест отключен**, телеметрия видна сквозь кузов,
рельеф и препятствия. Wheel дополнительно визуализирует свep подвески: серая ось полного
хода (хардпоинт → rest length) и форма свера (сфера для Sphere, две сферические «кепки» +
соединительная линия для Capsule) в текущей позиции колеса.

**Анти-джиттер текста (async physics):** физический тик идёт строго на 60 Гц, но движок САМ
интерполирует трансформы `USceneComponent` (кузов, колёса) на рендер-частоте — поэтому телеметрия
привязана К ИНТЕРПОЛИРОВАННЫМ ВИЗУАЛЬНЫМ компонентам, а не к solver body / physics-thread кэшам:
- кузов/трансмиссия: `Chassis->GetComponentTransform().TransformPosition(LocalOffset)`;
- ось: `GetComponentLocation()` (GT-трансформ компонента в интерполированной цепочке);
- колесо: мировой трансформ `TireMesh` (визуальный центр колеса), контакт = центр −
  `WheelRadiusCm` по up-оси шасси (`Wheel->GetVisualContactPointWorld()`), НЕ сырой
  `CachedImpactPoint` из physics thread.
Тики телеметрии — `TG_PostUpdateWork` (пешка и колесо): рисуем в самом конце кадра, когда все
визуальные меши уже размещены. В `DrawDebugString` везде `TestBaseActor = nullptr` и
`Duration = 0.f`: ненулевой base actor прибавляет свою мировую позицию к `TextLocation`
(двойной офсет = прыжки). Самописная экстраполяция по скорости НЕ используется — она расходится
с движковой интерполяцией async-физики.

Снапшот состояния колеса для HUD/BP: `Wheel->GetTelemetry()` → `FVehicleWheelTelemetry`.
