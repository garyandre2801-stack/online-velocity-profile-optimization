import casadi as ca
import numpy as np
import copy

g_earth = 9.81

class CasadiHelpers:

    def __init__(self, track_handler):
        """
        Initialize CasadiHelpers with a track handler.
        """
        self.s_augmented = np.concatenate((track_handler.s_coord(), track_handler.s_coord()[-1] + track_handler.s_coord()[1:], 2*track_handler.s_coord()[-1] + track_handler.s_coord()[1:]))  # 2 track length
        self.track_handler = track_handler
        
        # casadi interpolator instances
        self.x_interpolator = ca.interpolant('x', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.ref_line_x()))
        self.y_interpolator = ca.interpolant('y', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.ref_line_y()))
        self.z_interpolator = ca.interpolant('z', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.ref_line_z()))
        self.theta_interpolator = ca.interpolant('theta', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.theta()))
        self.mu_interpolator = ca.interpolant('mu', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.mu()))
        self.phi_interpolator = ca.interpolant('phi', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.phi()))
        self.w_tr_right_interpolator = ca.interpolant('w_tr_right', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.trackwidth_right()))
        self.w_tr_left_interpolator = ca.interpolant('w_tr_left', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.trackwidth_left()))
        self.Omega_x_interpolator = ca.interpolant('omega_x', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.omega_x()))
        self.Omega_y_interpolator = ca.interpolant('omega_y', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.omega_y()))
        self.Omega_z_interpolator = ca.interpolant('omega_z', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.omega_z()))
        self.dOmega_x_interpolator = ca.interpolant('domega_x', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.d_omega_x()))
        self.dOmega_y_interpolator = ca.interpolant('domega_y', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.d_omega_y()))
        self.dOmega_z_interpolator = ca.interpolant('domega_z', 'linear', [self.s_augmented], self.concatenate_arr(track_handler.d_omega_z()))
        

    def concatenate_arr(self, arr):
            return np.concatenate((arr, arr[1:], arr[1:]))  # 2 track lengths
    

    def calc_apparent_accelerations(
                self, V, n, chi, ax, ay, s, h,
                neglect_w_omega_y: bool = False, neglect_w_omega_x: bool = False, neglect_euler: bool = False, 
                neglect_centrifugal: bool = False, neglect_w_dot: bool = False, neglect_V_omega: bool = False,
        ):
            
            mu = self.mu_interpolator(s)
            phi = self.phi_interpolator(s)
            Omega_x = self.Omega_x_interpolator(s)
            dOmega_x = self.dOmega_x_interpolator(s)
            Omega_y = self.Omega_y_interpolator(s)
            dOmega_y = self.dOmega_y_interpolator(s)
            Omega_z = self.Omega_z_interpolator(s)
            dOmega_z = self.dOmega_z_interpolator(s)

            s_dot = (V * ca.cos(chi)) / (1.0 - n * Omega_z)
            w = n * Omega_x * s_dot

            V_dot = ax
            if not neglect_w_omega_y:
                V_dot += w * (Omega_x * ca.sin(chi) - Omega_y * ca.cos(chi)) * s_dot

            n_dot = V * ca.sin(chi)

            chi_dot = ay / V - Omega_z * s_dot
            if not neglect_w_omega_x:
                chi_dot += w * (Omega_x * ca.cos(chi) + Omega_y * ca.sin(chi)) * s_dot / V

            s_ddot = ((V_dot * ca.cos(chi) - V * ca.sin(chi) * chi_dot) * (1.0 - n * Omega_z) - (V * ca.cos(chi)) * (- n_dot * Omega_z - n * dOmega_z * s_dot)) / (1.0 + 2.0 * n * Omega_z + n ** 2 * Omega_z ** 2)

            omega_x_dot = 0.0
            omega_y_dot = 0.0
            if not neglect_euler:
                omega_x_dot = (dOmega_x * s_dot * ca.cos(chi) - Omega_x * ca.sin(chi) * chi_dot + dOmega_y * s_dot * ca.sin(chi) + Omega_y * ca.cos(chi) * chi_dot) * s_dot + (Omega_x * ca.cos(chi) + Omega_y * ca.sin(chi)) * s_ddot
                omega_y_dot = (-dOmega_x * s_dot * ca.sin(chi) - Omega_x * ca.cos(chi) * chi_dot + dOmega_y * s_dot * ca.cos(chi) - Omega_y * ca.sin(chi) * chi_dot) * s_dot + (- Omega_x * ca.sin(chi) + Omega_y * ca.cos(chi)) * s_ddot

            omega_x = 0.0
            omega_y = 0.0
            omega_z = 0.0
            if not neglect_centrifugal:
                omega_x = (Omega_x * ca.cos(chi) + Omega_y * ca.sin(chi)) * s_dot
                omega_y = (- Omega_x * ca.sin(chi) + Omega_y * ca.cos(chi)) * s_dot
                omega_z = Omega_z * s_dot + chi_dot

            w_dot = 0.0
            if not neglect_w_dot:
                w_dot = n_dot * Omega_x * s_dot + n * dOmega_x * s_dot ** 2 + n * Omega_x * s_ddot

            V_omega = 0.0
            if not neglect_V_omega:
                V_omega = (- Omega_x * ca.sin(chi) + Omega_y * ca.cos(chi)) * s_dot * V

            if h == 0.0:
                ax_tilde = ax + g_earth * (- ca.sin(mu) * ca.cos(chi) + ca.cos(mu) * ca.sin(phi) * ca.sin(chi))
                ay_tilde = ay + g_earth * (ca.sin(mu) * ca.sin(chi) + ca.cos(mu) * ca.sin(phi) * ca.cos(chi))
                g_tilde = (Omega_x * ca.sin(chi) - Omega_y * ca.cos(chi)) * s_dot * V + g_earth * ca.cos(mu) * ca.cos(phi) 
            
            else :
                ax_tilde = ax + omega_y_dot * h - omega_z * omega_x * h + g_earth * (- ca.sin(mu) * ca.cos(chi) + ca.cos(mu) * ca.sin(phi) * ca.sin(chi))
                ay_tilde = ay + omega_x_dot * h + omega_z * omega_y * h + g_earth * (ca.sin(mu) * ca.sin(chi) + ca.cos(mu) * ca.sin(phi) * ca.cos(chi))
                g_tilde = ca.fmax(w_dot - V_omega + (omega_x ** 2 - omega_y ** 2) * h + g_earth * ca.cos(mu) * ca.cos(phi), 0.0)


            return ax_tilde, ay_tilde, g_tilde
    