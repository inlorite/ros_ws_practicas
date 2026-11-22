# Estado cinemático de las articulaciones del robot en un instante de tiempo.
#
# Empaqueta en un único mensaje la posición, la velocidad y la aceleración de
# todas las articulaciones. Los tres vectores siguen el orden de "nombres":
# posicion[i], velocidad[i] y aceleracion[i] pertenecen a la articulación nombres[i].

# Marca de tiempo de la muestra (la misma que la del /joint_states del que procede)
std_msgs/Header header

# Nombre de la trayectoria a la que pertenece la muestra
string trayectoria

# Nombres de las articulaciones
string[] nombres

# Posición articular [rad]
float64[] posicion

# Velocidad articular [rad/s]
float64[] velocidad

# Aceleración articular [rad/s^2]
float64[] aceleracion
