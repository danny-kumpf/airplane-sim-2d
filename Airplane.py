import numpy as np
import helpers
import pygame


class Airplane:
    def __init__(self):
        self.is_crashed = False
        self.gear_deployed = True

        # Initial State (steady glide) -----------
        self.x_cm = np.array([0.0, 0.6])
        self.v_cm = np.array([60.0, 0.0])
        self.theta = 0  # 5 * 2 * pi / 360
        # self.theta = np.pi / 4  # 5 * 2 * pi / 360
        self.omega = 0
        self.rot_mtx = helpers.rotmat_2d(self.theta)

        # Plane Properties - ----------------
        self.m = 500.0  # kg
        self.I = 3000.0
        self.T = 0.0  # thrust scalar
        self._orientation0 = np.array(
            [1.0, 0.0]
        )  # ref. config. orientation vector of plane
        self.orientation = self._orientation0

        # Internal plane properties
        self._cL = 1.0  # some sort of coeff of lift
        self._cD = 0.02

        # Plane functional Geometry
        self.tail_angle = (
            0  # -10.0 * 2.0 * np.pi / 360.0  # angle of tail relative to plane
        )
        self._AW = 20.0  # wing area
        self._AT = 4.0  # tail area
        self._dW = 0.25  # dist of wing to plane CM
        self._dT = 4.0  # dist of tail to plane CM
        self._rT0 = (
            self._dT * -1.0 * self._orientation0
        )  # relative position of tail, ref config
        self._rW0 = self._dW * -1.0 * self._orientation0

        # Give it landing gear
        self._front_attch0 = np.array([2.5, -0.5])
        self._rear_attch0 = np.array([-2.5, -0.5])
        down = np.array([0.0, -1.0])
        self.front_gear = LandingGear(self, self._front_attch0, down, 0.75)
        self.rear_gear = LandingGear(self, self._rear_attch0, down, 0.75)

        # Aesthetic only geometry
        body_len = 7.0  # length of fuselage
        body_height = 1.0  # height of fuselage
        body_offset = np.array([-0.5, 0])  # CM-to-fuselage-centroid vector
        self._body_coords0 = (
            body_offset
            + np.array(
                [
                    np.array([-body_len / 2, -body_height / 2]),
                    np.array([body_len / 2, -body_height / 2]),
                    np.array([body_len / 2 + body_height, 0]),
                    np.array([body_len / 2, body_height / 2]),
                    np.array([-body_len / 2, body_height / 2]),
                    np.array([-body_len / 2 - body_height, body_height]),
                ]
            )
        ).transpose()

        wing_len = 2.0  # length of wing
        wing_height = 0.25  # height of wing
        wing_offset = self._rW0  # CM-to-wing-centroid vector
        self._wing_coords0 = (
            wing_offset
            + np.array(
                [
                    np.array([-wing_len / 2, -wing_height / 2]),
                    np.array([wing_len / 2, -wing_height / 2]),
                    np.array([wing_len / 2, wing_height / 2]),
                    np.array([-wing_len / 2, wing_height / 2]),
                ]
            )
        ).transpose()

        tail_len = 1.0  # length of tail
        tail_height = 0.125  # height of tail
        self._tail_offset = (
            np.array([-body_len / 2, 0]) + body_offset
        )  # CM-to-tail-centroid vector
        self._tail_coords0 = np.array(
            [
                np.array([-tail_len / 2, -tail_height / 2]),
                np.array([tail_len / 2, -tail_height / 2]),
                np.array([tail_len / 2, tail_height / 2]),
                np.array([-tail_len / 2, tail_height / 2]),
            ]
        ).transpose()

        # Parameters of visual objects
        self._BODY_COLOR = (255, 0, 0)
        self._TAIL_COLOR = (0, 255, 0)
        self._WING_COLOR = (0, 0, 255)

    def recalculate_state(self, dt):
        """do one time step's worth of physics"""
        rho = 1  # hardcode for now

        self.rot_mtx = helpers.rotmat_2d(self.theta)
        self.orientation = self.rot_mtx.dot(self._orientation0)
        tail_rot_mtx = helpers.rotmat_2d(self.tail_angle)

        # Get tail forces
        tail = tail_rot_mtx.dot(self.rot_mtx.dot(self._orientation0))
        x_tail = -1 * self._dT * self.orientation  # wrt the plane CM
        v_tail = self.v_cm + self.omega * np.array([-x_tail[1], x_tail[0]])
        tail_lift, tail_drag = self._lift_drag(
            v_tail, tail, self._AT, self._cL, self._cD, rho
        )

        # get wing forces
        wing = self.orientation
        x_wing = -1 * self._dW * self.orientation  # wrt the plane CM
        v_wing = self.v_cm + self.omega * np.array([-x_wing[1], x_wing[0]])
        wing_lift, wing_drag = self._lift_drag(
            v_wing, wing, self._AW, self._cL, self._cD, rho
        )

        # Landing gear forces
        if self.gear_deployed:
            fgear_f = self.front_gear.F * -1 * self.front_gear.lg_hat
            rgear_f = self.rear_gear.F * -1 * self.rear_gear.lg_hat
        else:
            fgear_f = 0.0 * self.front_gear.lg_hat
            rgear_f = 0.0 * self.rear_gear.lg_hat

        # Other forces
        thrust = self.T * self.orientation
        g0 = 9.80665
        g = g0 * np.array([0.0, -1.0])

        # Calculate accelerations
        v_dot = (
            thrust
            + self.m * g
            + tail_lift
            + wing_lift
            + tail_drag
            + wing_drag
            + fgear_f
            + rgear_f
        ) / self.m
        omega_dot = (
            helpers.cross_2d(x_tail, tail_lift + tail_drag)
            + helpers.cross_2d(x_wing, wing_lift + wing_drag)
            + helpers.cross_2d(self._front_attch0, fgear_f)
            + helpers.cross_2d(self._rear_attch0, rgear_f)
        ) / self.I

        # Update the state variables
        self.x_cm += dt * self.v_cm
        self.theta += dt * self.omega
        self.v_cm += dt * v_dot
        self.omega += dt * omega_dot

        # Update the landing gear AFTER the plane (Avoids stuttering)
        self.front_gear.update(self, dt)
        self.rear_gear.update(self, dt)

    @staticmethod
    def _lift_drag(velocity, orientation, area, cL, cD, rho):
        # Find Tail lift and drag forces -------------------
        if np.linalg.norm(velocity) < 1e-14:
            lift = np.array([0, 0])
            drag = np.array([0, 0])
        else:
            v_hat = velocity / np.linalg.norm(velocity)

            # tail angle of attack
            aoa = np.arctan2(
                helpers.cross_2d(v_hat, orientation), helpers.dot_2d(v_hat, orientation)
            )

            L_hat = helpers.rotmat_2d(np.pi / 2).dot(v_hat)  # lift direction perp to V
            f0AirT = 0.5 * rho * area * np.linalg.norm(velocity) ** 2  # 1/2 rho A v^2
            lift = f0AirT * (cL * np.sin(2 * aoa)) * L_hat  # lift force vector
            drag = (
                f0AirT * (cD + cL * (1 - np.cos(2 * aoa))) * (-v_hat)
            )  # drag force vector

        return lift, drag

    def calculate_vertices(self):
        # numpy makes a vertical vector need TWO indices...
        # I think I need to redo all of this with horizontal vectors
        # rotmat = helpers.rotmat_2d(self.theta)
        tail_rotmat = helpers.rotmat_2d(2 * self.tail_angle)
        body_coords = (self.rot_mtx.dot(self._body_coords0).T + self.x_cm).T
        wing_coords = (self.rot_mtx.dot(self._wing_coords0).T + self.x_cm).T
        tail_coords = (
            tail_rotmat.dot(self.rot_mtx.dot(self._tail_coords0)).T
            + self.x_cm
            + self.rot_mtx.dot(self._tail_offset)
        ).T
        self.is_crashed = True in [item < 0 for item in body_coords[1]]
        return body_coords, wing_coords, tail_coords

    def draw(self, pygame_screen, camera_pos, screen_size_m, ppm):
        body_coords, wing_coords, tail_coords = self.calculate_vertices()
        disp_body_coords = helpers.real_coords_to_disp_coords(
            body_coords, camera_pos, screen_size_m, ppm
        )
        disp_wing_coords = helpers.real_coords_to_disp_coords(
            wing_coords, camera_pos, screen_size_m, ppm
        )
        disp_tail_coords = helpers.real_coords_to_disp_coords(
            tail_coords, camera_pos, screen_size_m, ppm
        )

        pygame.draw.polygon(pygame_screen, self._BODY_COLOR, disp_body_coords)
        pygame.draw.polygon(pygame_screen, self._WING_COLOR, disp_wing_coords)
        pygame.draw.polygon(pygame_screen, self._TAIL_COLOR, disp_tail_coords)

        if self.gear_deployed:
            self.front_gear.draw(pygame_screen, camera_pos, screen_size_m, ppm)
            self.rear_gear.draw(pygame_screen, camera_pos, screen_size_m, ppm)


class LandingGear:
    def __init__(self, A, x_attch0, lg_hat0, L0):
        # self.k = 5000   # N/m (these work with len = 1.0)
        # self.b = 2000      # N/(m/s)
        # self.m = 20          # KG, mass of wheel
        self.k = 7500  # N/m
        self.b = 300  # N/(m/s)
        self.m = 20  # KG, mass of wheel

        self.x_attch0 = x_attch0  # Plane CM to attachment point in ref frame
        self.lg_hat0 = lg_hat0  # Unit vector from attach pt to wheel in ref frame
        self.lg_hat = lg_hat0

        self.L0 = L0  # meters, neutral length of strut
        self.L = L0  # length of the strut
        self.L_dot = 0  # velocity of length strut
        self.F = 0  # Current outward force

        # Tip of gear pos and vel (wheel)
        self.x_whl = A.x_cm + self.x_attch0 + self.L * self.lg_hat0
        self.v_whl = np.array([0.0, 0.0])

        # aerodynamic properties
        self.cD = 0.02
        self.cL = 0
        self.area = 1  # m^2

        # Aesthetic only geometry
        self.r_whl = 0.2  # wheel radius

        self.hwidth = 0.05  # width of gear strut
        self._strut_coords0 = (
            self.x_attch0
            + np.array(
                [
                    np.array([-self.hwidth, -(self.L0 - self.r_whl)]),
                    np.array([self.hwidth, -(self.L0 - self.r_whl)]),
                    np.array([self.hwidth, 0]),
                    np.array([-self.hwidth, 0]),
                ]
            )
        ).transpose()
        self.strut_coords = self._strut_coords0
        self._STRUT_COLOR = (255, 0, 255)

        self._whl_coords0 = self.x_attch0 + np.array([0.0, -(self.L0 - self.r_whl)])
        self.whl_coords = self._whl_coords0

    def update(self, A, dt):

        last_x_whl = self.x_whl  # keep track to calculate velocity
        last_L = self.L

        x_attch = A.x_cm + A.rot_mtx.dot(self.x_attch0)
        self.lg_hat = A.rot_mtx.dot(self.lg_hat0)
        x_whl_free = self.x_whl + self.v_whl * dt
        self.L = abs(helpers.dot_2d(x_attch - x_whl_free, self.lg_hat))
        self.x_whl = x_attch + self.L * self.lg_hat
        if self.x_whl[1] < 0:
            # Wheel is underground. Limit its length.
            self.L = x_attch[1] / abs(self.lg_hat[1])
            self.x_whl = x_attch + self.L * self.lg_hat
            self.v_whl = (self.x_whl - last_x_whl) / dt
            self.L_dot = (self.L - last_L) / dt
            self.F = -1 * self.k * (self.L - self.L0) - self.b * (self.L_dot)
        else:
            # Free standing wheel. Do physics on it.
            self.L_dot = (self.L - last_L) / dt
            self.F = -1 * self.k * (self.L - self.L0) - self.b * (self.L_dot)
            g0 = 9.80665
            g = g0 * np.array([0.0, -1.0])
            v_whl_dot = (self.lg_hat * self.F + g) / self.m
            self.v_whl += dt * v_whl_dot

        self._strut_coords0 = (
            self.x_attch0
            + np.array(
                [
                    np.array([-self.hwidth, -(self.L - self.r_whl)]),
                    np.array([self.hwidth, -(self.L - self.r_whl)]),
                    np.array([self.hwidth, 0]),
                    np.array([-self.hwidth, 0]),
                ]
            )
        ).transpose()
        self.strut_coords = (A.rot_mtx.dot(self._strut_coords0).T + A.x_cm).T
        self._whl_coords0 = self.x_attch0 + np.array([0.0, -(self.L - self.r_whl)])
        self.whl_coords = A.rot_mtx.dot(self._whl_coords0) + A.x_cm

    def draw(self, pygame_screen, camera_pos, screen_size_m, ppm):

        disp_strut_coords = helpers.real_coords_to_disp_coords(
            self.strut_coords, camera_pos, screen_size_m, ppm
        )
        disp_whl_coords = helpers.real_coords_to_disp_coords(
            self.whl_coords, camera_pos, screen_size_m, ppm
        )[0]

        pygame.draw.polygon(pygame_screen, self._STRUT_COLOR, disp_strut_coords)
        pygame.draw.circle(
            pygame_screen,
            self._STRUT_COLOR,
            [int(x) for x in disp_whl_coords],
            int(self.r_whl * ppm),
        )


if __name__ == "__main__":
    A = Airplane()
    bc = A.calculate_vertices()
    print(bc)
