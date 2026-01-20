use crate::types::*;
use crate::errors::PhysicsError;
use glam::{Vec3, Quat};

pub trait PhysicsBackend {
    /// Выполняет один шаг симуляции.
    /// 
    /// dt — время в секундах (обычно 1.0 / 60.0 или 1.0 / 120.0).
    /// 
    /// Важно:
    /// - вызывай каждый кадр в fixed update (не в render loop)
    /// - если dt <= 0 — ничего не делает
    /// - если dt слишком большой (> 0.1) — возможна нестабильность
    fn step(&mut self, dt: f32);

    /// Устанавливает глобальную гравитацию.
    /// 
    /// Единицы: м/с².
    /// 
    /// Примеры:
    /// - Земля: Vec3::new(0.0, -9.81, 0.0)
    /// - Луна: Vec3::new(0.0, -1.62, 0.0)
    /// - Невесомость: Vec3::ZERO
    fn set_gravity(&mut self, gravity: Vec3);

    /// Создаёт новое тело (объект).
    /// 
    /// params — описание (позиция, масса, kinematic).
    /// 
    /// Возвращает BodyId — уникальный номер тела.
    /// 
    /// Пример — падающий камень:
    /// ```ignore
    /// let stone = backend.create_body(BodyParams {
    ///     position: Vec3::new(0.0, 5.0, 0.0),
    ///     rotation: Quat::IDENTITY,
    ///     mass: 8.0,
    ///     is_kinematic: false,
    /// }).unwrap();
    /// ```
    fn create_body(&mut self, params: BodyParams) -> Result<BodyId, PhysicsError>;

    /// Удаляет тело и все соединения с ним.
    /// 
    /// После вызова ID тела становится недействительным.
    fn remove_body(&mut self, id: BodyId);

    /// Получает текущую позицию и поворот тела.
    /// 
    /// Вызывай после step() — это данные для рендера.
    /// 
    /// Возвращает None, если тела больше нет.
    fn get_transform(&self, id: BodyId) -> Option<(Vec3, Quat)>;

    /// Устанавливает позицию и поворот (только для kinematic тел).
    /// 
    /// Пример — перемещение руки персонажа:
    /// ```ignore
    /// backend.set_transform(hand_id, new_pos, new_rot);
    /// ```
    fn set_transform(&mut self, id: BodyId, pos: Vec3, rot: Quat) -> Result<(), PhysicsError>;

    /// Создаёт соединение между двумя телами.
    /// 
    /// a, b — номера тел.
    /// params — настройки (см. JointParams).
    /// 
    /// Пример — верёвка:
    /// ```ignore
    /// let rope = backend.create_joint(stone, hand, JointParams {
    ///     joint_type: JointType::Rope,
    ///     local_anchor_a: Vec3::ZERO,
    ///     local_anchor_b: Vec3::new(0.0, 0.5, 0.0),
    ///     max_length: Some(3.0),
    ///     break_force: Some(5000.0),
    ///     ..Default::default()
    /// }).unwrap();
    /// ```
    fn create_joint(&mut self, a: BodyId, b: BodyId, params: JointParams) -> Result<JointId, PhysicsError>;

    /// Удаляет соединение.
    fn remove_joint(&mut self, id: JointId);

    /// Получает силу, действующую на соединение (Н).
    /// 
    /// Используй для разрушения.
    /// 
    /// Пример:
    /// ```ignore
    /// if let Some(force) = backend.get_joint_force(joint) {
    ///     if force.length() > 5000.0 {
    ///         backend.remove_joint(joint);
    ///     }
    /// }
    /// ```
    fn get_joint_force(&self, id: JointId) -> Option<Vec3>;

    /// Рейкаст — первое попадание луча.
    /// 
    /// direction — **должен быть нормализованным** (length ≈ 1.0).
    /// 
    /// Что значит "нормализованный":
    /// - direction.length() ≈ 1.0
    /// - если length = 2.0 — луч будет в 2 раза короче
    /// - если length = 0.5 — луч будет в 2 раза длиннее
    /// 
    /// Как правильно:
    /// ```ignore
    /// let dir = (target - origin).normalize_or_zero();
    /// ```
    fn raycast_first(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
        filter: Option<&dyn Fn(BodyId) -> bool>,
    ) -> Option<RaycastHit>;

    /// Рейкаст — все попадания (отсортированы по расстоянию).
    fn raycast_all(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
        filter: Option<&dyn Fn(BodyId) -> bool>,
    ) -> Vec<RaycastHit>;

    /// Применяет импульс (рывок) к телу.
    /// 
    /// impulse — вектор импульса (кг·м/с).
    /// at_point — точка приложения (None = центр масс).
    fn apply_impulse(&mut self, body: BodyId, impulse: Vec3, at_point: Option<Vec3>);
}
