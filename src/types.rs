use glam::{Vec3, Quat};

/// Айди тела это номер объекта в физике
/// Как выглядит:
/// - создаёте тело, получаете BodyId(1)
/// - используете этот айди для get_transform, create_joint, raycast и иак далее
/// - удаляеете тело, этот номер становится недействительным
/// - не храните старые айди а то будет ошибка BodyNotFound
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct BodyId(pub(crate) u64);

/// ID соединения — номер верёвки, пружины, петли и так далее зависит от использование
/// Особенности:
/// - создаётся через create_joint
/// - удаляется через remove_joint
/// - удаляется автоматически если удалить одно из тел
/// - используется для get_joint_force (проверка разрушения)
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct JointId(pub(crate) u64);

/// Типы соединений
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum JointType {
    /// Всё намертво склеено и объекты ведут себя как один.
    /// В игре: две части разрушаемого ящика, пока не сломали
    Fixed,

    /// Вращается только вокруг одной оси — как дверная петля
    /// В игре: дверь, рычаг, рукоятка, колесо без подвески
    Revolute,

    /// Двигается только по прямой — как поршень
    /// В игре: выдвижной мост, лифт, ещё чёт сорян не придумал
    Prismatic,

    /// Шаровой шарнир свободно вращается во все стороны
    /// В игре: маятник, звенья цепи, подвесная лампа
    Spherical,

    /// Фиксированное расстояние — жёсткая штанга
    /// В игре: жёсткая связь между двумя частями механизма
    Distance,

    /// Пружина + амортизатор эт подвеска или батут
    /// В игре: подвеска машины, батут, амортизатор двери
    Spring,

    /// Верёвка тянет, когда растянута не толкает.
    /// В игре: камень на верёвке, цепь, трос крана
    Rope,
}

/// Параметры соединения самая важная структура
/// Заполняйте только нужные поля, остальные оставляйте None или default
///
/// Как заполнять:
/// - joint_type обязательно
/// - local_anchor_a / b почти всегда
/// - axis для Revolute и Prismatic
/// - rest_length, stiffness, damping для Spring
/// - max_length для Rope
/// - break_force для разрушения
///
/// Верёвка 3 метра:
/// ```ignore
/// JointParams {
/// joint_type: JointType::Rope,
/// local_anchor_a: Vec3::ZERO,
/// local_anchor_b: Vec3::new(0.0, 0.5, 0.0),
/// max_length: Some(3.0),
/// break_force: Some(5000.0),
/// ..Default::default()
/// }
/// ```
///
/// Пружина подвески:
/// ```ignore
/// JointParams {
/// joint_type: JointType::Spring,
/// local_anchor_a: Vec3::new(0.0, -0.4, 0.0),
/// local_anchor_b: Vec3::ZERO,
/// rest_length: Some(0.8),
/// stiffness: Some(45000.0),
/// damping: Some(3500.0),
/// break_force: Some(15000.0),
/// ..Default::default()
/// }
/// ```
#[derive(Clone, Debug)]
pub struct JointParams {
    /// Тип соединения обязательно. Без него будет ошибка InvalidInput
    pub joint_type: JointType,

    /// Точка крепления на первом теле (относительно центра масс)
    /// Обычно Vec3::ZERO прямо в центре
    pub local_anchor_a: Vec3,

    /// Точка крепления на втором теле.
    pub local_anchor_b: Vec3,

    /// Ось (Revolute/Prismatic) длина = 1.0
    /// Примеры:
    /// - Vec3::Y это вертикальная ось (дверь)
    /// - Vec3::X это горизонтальная ось (колесо)
    ///
    /// Ошибка, если длина это 1.0 (примерно)
    pub axis: Option<Vec3>,

    /// Лимиты угла (Revolute) радианы
    /// Примеры:
    /// - Some((0.0, 1.57)) это 0–90 градусов
    /// - None это 360 градусов
    pub angular_limits: Option<(f32, f32)>,
    
    /// Лимиты перемещения (Prismatic), метры.
    ///
    /// Примеры:
    /// - Some((0.0, 2.0)) это 0–2 м
    /// - None без ограничений
    pub linear_limits: Option<(f32, f32)>,
    
    /// Длина покоя, метры
    /// Примеры:
    /// - 0.8 это подвеска
    /// - 2.5 это верёвка
    /// - 0.0 это Rope может сжиматься
    pub rest_length: Option<f32>,

    /// Жёсткость пружины (Spring), Н/м
    /// 
    /// Типичные значения:
    /// 5_000–15_000 это мягкая
    /// 20_000–50_000 это обычная машина
    /// 60_000–150_000 это спортивная
    /// больше 300_000 это почти Fixed
    pub stiffness: Option<f32>,

    /// Демпфирование пружины (Spring), Н с/м
    ///
    /// Типичные значения:
    /// 500–2_000 это много качаний
    /// 2_000–6_000 это 1–2 качания
    /// 8_000–20_000 это почти мгновенно
    pub damping: Option<f32>,

    /// Максимальная длина (Rope) в метрах
    /// Примеры: 1.5–5.0 м
    pub max_length: Option<f32>,

    /// Порог разрушения (Н)
    ///
    /// Типичные значения:
    /// 5_000–15_000 это хрупкая верёвка
    /// 30_000–100_000 это стальная цепь
    pub break_force: Option<f32>,
}

/// Параметры коллайдера
#[derive(Clone, Debug)]
pub struct ColliderParams {
    /// Форма обязательно, если collider не None
    pub shape: ColliderShapeDesc,

    /// Трение (0.0 — скользко, 1.0 — сильно тормозит)
    pub friction: f32,

    /// Отскок (0.0 — гасит всё, 1.0 — идеальный бильярд)
    pub restitution: f32,

    /// Сенсор — не сталкивается, только детектит (для триггеров, зоны температуры и так далее)
    pub sensor: bool,
}

/// Поддерживаемые формы коллайдеров
#[derive(Clone, Debug)]
pub enum ColliderShapeDesc {
    Cuboid { hx: f32, hy: f32, hz: f32 },
    Ball { radius: f32 },
    Capsule { half_height: f32, radius: f32 },
}

/// Параметры тела
#[derive(Clone, Debug)]
pub struct BodyParams {
    /// Где появляется объект (метры)
    pub position: Vec3,

    /// Как повёрнут (Quat::IDENTITY = без поворота)
    pub rotation: Quat,

    /// Масса в кг.
    /// 0.0 = статический
    pub mass: f32,

    /// true = пользователь сам двигает (set_transform)
    pub is_kinematic: bool,

    /// Коллайдер (если None это тело без коллизий и raycast не сработает)
    pub collider: Option<ColliderParams>,
}

/// Результат рейкаста
#[derive(Clone, Debug)]
pub struct RaycastHit {
    pub body: BodyId,
    pub point: Vec3,
    pub normal: Vec3,
    pub distance: f32,
}

/// Фильтр рейкаста
pub type RaycastFilter = dyn Fn(BodyId) -> bool;
