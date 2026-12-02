#ifndef FLIGHT_MANAGER_H_
#define FLIGHT_MANAGER_H_

typedef struct {

	float roll;				// deg, + = right side down
	float pitch;			// deg, + = nose up
	float heading;			// deg, 0 to 360

	float altitude;			// m, 0 = altitude at startup
	float vertical_speed;	// m/s, + = climbing

} flight_data_t;

void flight_manager_update_attitude(float ax, float ay, float az,
									float gx, float gy, float gz,
									float dt);
void flight_manager_update_altitude(float pressure, float dt);
const flight_data_t *flight_manager_get_data(void);

#endif /* FLIGHT_MANAGER_H_ */
