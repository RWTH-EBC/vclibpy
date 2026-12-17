import logging

import numpy as np

from vclibpy.datamodels import FlowsheetState, Inputs
from vclibpy.components.heat_exchangers import ntu, ExternalHeatExchanger
from vclibpy.components.heat_exchangers.utils import separate_phases, get_condenser_phase_temperatures_and_alpha

logger = logging.getLogger(__name__)

# Below this temperature difference over the two-phase zone, it is treated as isothermal [K]
MIN_GLIDE = 0.01


def two_phase_cp(state_a, state_b, consider_glide: bool) -> float:
    """
    Effective specific heat capacity of the refrigerant in the two-phase zone between two states.

    Without glide (pure fluids, azeotropes or consider_glide=False) the zone is isothermal and the
    heat capacity infinite. With glide (zeotropic mixtures), a linear temperature profile over the
    enthalpy is assumed: cp = dh / dT. The two-phase zone is then calculated like a single-phase
    zone with finite heat capacity rate, so that the temperature difference to the secondary medium
    follows the glide instead of using the dew (condenser) or inlet (evaporator) temperature only.

    Args:
        state_a (ThermodynamicState): One end of the two-phase zone
        state_b (ThermodynamicState): Other end of the two-phase zone
        consider_glide (bool): If False, always return infinity (isothermal, default behaviour)

    Returns:
        float: Effective specific heat capacity in J/(kg K)
    """
    dT = state_a.T - state_b.T
    if not consider_glide or abs(dT) < MIN_GLIDE:
        return np.inf
    return (state_a.h - state_b.h) / dT


class MovingBoundaryNTUCondenser(ExternalHeatExchanger):
    """
    Condenser class which implements the actual `calc` method.

    Assumptions:
    - No phase changes in secondary medium
    - cp of secondary medium is constant over heat-exchanger
    - Two-phase zone isothermal at the dew temperature, unless `consider_glide` is True
      (then linear temperature profile from dew to bubble temperature, see `two_phase_cp`)

    See parent classes for arguments.
    """
    consider_glide: bool = False

    def calc(self, inputs: Inputs, fs_state: FlowsheetState) -> (float, float):
        """
        Calculate the heat exchanger with the NTU-Method based on the given inputs.

        The flowsheet state can be used to save important variables
        during calculation for later analysis.

        Both return values are used to check if the heat transfer is valid or not.

        Args:
            inputs (Inputs): The inputs for the calculation.
            fs_state (FlowsheetState): The flowsheet state to save important variables.

        Returns:
            Tuple[float, float]:
                error: Error in percentage between the required and calculated heat flow rates.
                dT_min: Minimal temperature difference (can be negative).
        """
        # First we separate the flow:
        Q_sc, Q_lat, Q_sh, state_q0, state_q1 = separate_phases(
            m_flow=self.m_flow,
            med_prop=self.med_prop,
            state_max=self.state_inlet,
            state_min=self.state_outlet,
            p=self.state_inlet.p
        )
        Q = Q_sc + Q_lat + Q_sh

        T_in, T_out, dT, m_flow = inputs.condenser.get_all_inputs(cp=self.cp_secondary, Q=Q)
        self.m_flow_secondary = m_flow

        T_in, T_sc, T_sh, T_out = get_condenser_phase_temperatures_and_alpha(
            heat_exchanger=self, inputs=inputs,
            Q_sc=Q_sc, Q_lat=Q_lat, Q_sh=Q_sh
        )

        tra_prop_med = self.calc_transport_properties_secondary_medium((T_in + T_out) / 2)
        alpha_med_wall = self.calc_alpha_secondary(tra_prop_med)

        # 1. Regime: Subcooling
        Q_sc_ntu, A_sc = 0, 0
        if not np.isclose(Q_sc, 0) and not np.isclose(state_q0.T, self.state_outlet.T):
            primary_cp = ((state_q0.h - self.state_outlet.h) / (state_q0.T - self.state_outlet.T))
            # Get transport properties:
            tra_prop_ref_con = self.med_prop.calc_mean_transport_properties(state_q0, self.state_outlet)
            alpha_ref_wall = self.calc_alpha_liquid(tra_prop_ref_con)

            # Only use still available area:
            k_sc = self.calc_k(alpha_pri=alpha_ref_wall, alpha_sec=alpha_med_wall)
            Q_sc_ntu, A_sc = ntu.calc_Q_with_available_area(
                heat_exchanger=self,
                k=k_sc,
                Q_required=Q_sc,
                A_available=self.A,
                dT_max=(state_q0.T - T_in),
                m_flow_secondary_cp=self.m_flow_secondary_cp,
                m_flow_primary_cp=self.m_flow * primary_cp,
            )


        # 2. Regime: Latent heat exchange
        Q_lat_ntu, A_lat = 0, 0
        if not np.isclose(Q_lat, 0):
            primary_cp = two_phase_cp(state_q1, state_q0, self.consider_glide)
            # Get transport properties:
            alpha_ref_wall = self.calc_alpha_two_phase(
                state_q0=state_q0,
                state_q1=state_q1,
                fs_state=fs_state,
                inputs=inputs
            )
            k_lat = self.calc_k(
                alpha_pri=alpha_ref_wall,
                alpha_sec=alpha_med_wall
            )
            Q_lat_ntu, A_lat = ntu.calc_Q_with_available_area(
                heat_exchanger=self,
                k=k_lat,
                Q_required=Q_lat,
                A_available=self.A - A_sc,
                dT_max=(state_q1.T - T_sc),
                m_flow_secondary_cp=self.m_flow_secondary_cp,
                m_flow_primary_cp=self.m_flow * primary_cp,
            )
            logger.debug(f"con_lat: pri: {round(alpha_ref_wall, 2)} sec: {round(alpha_med_wall, 2)}")

        # 3. Regime: Superheat heat exchange
        Q_sh_ntu, A_sh = 0, 0
        if not np.isclose(Q_sh, 0) and not np.isclose(self.state_inlet.T, state_q1.T):
            primary_cp = ((self.state_inlet.h - state_q1.h) / (self.state_inlet.T - state_q1.T))
            # Get transport properties:
            tra_prop_ref_con = self.med_prop.calc_mean_transport_properties(self.state_inlet, state_q1)
            alpha_ref_wall = self.calc_alpha_gas(tra_prop_ref_con)

            # Only use still available area:
            A_sh = self.A - A_sc - A_lat
            k_sh = self.calc_k(
                alpha_pri=alpha_ref_wall,
                alpha_sec=alpha_med_wall
            )
            Q_sh_ntu = ntu.calc_Q_ntu(
                dT_max=(self.state_inlet.T - T_sh),
                k=k_sh,
                m_flow_secondary_cp=self.m_flow_secondary_cp,
                m_flow_primary_cp=self.m_flow * primary_cp,
                flow_type=self.flow_type,
                A=A_sh
            )
            logger.debug(f"con_sh: pri: {round(alpha_ref_wall, 2)} sec: {round(alpha_med_wall, 2)}")

        Q_ntu = Q_sh_ntu + Q_sc_ntu + Q_lat_ntu
        error = (Q_ntu / Q - 1) * 100
        # Get possible dT_min:
        dT_min_in = self.state_outlet.T - T_in
        dT_min_out = self.state_inlet.T - T_out
        dT_min_LatSH = state_q1.T - T_sh

        fs_state.set(name="A_con_sh", value=A_sh, unit="m2",
                     description="Area for superheat heat exchange in condenser")
        fs_state.set(name="A_con_lat", value=A_lat, unit="m2", description="Area for latent heat exchange in condenser")
        fs_state.set(name="A_con_sc", value=A_sc, unit="m2",
                     description="Area for subcooling heat exchange in condenser")

        return error, min(dT_min_in,
                          dT_min_LatSH,
                          dT_min_out)


class MovingBoundaryNTUEvaporator(ExternalHeatExchanger):
    """
    Evaporator class which implements the actual `calc` method.

    Assumptions:
    - No phase changes in secondary medium
    - cp of secondary medium is constant over heat-exchanger
    - Two-phase zone isothermal at the inlet temperature, unless `consider_glide` is True
      (then linear temperature profile from inlet to dew temperature, see `two_phase_cp`)

    See parent classes for arguments.
    """
    consider_glide: bool = False

    def calc(self, inputs: Inputs, fs_state: FlowsheetState) -> (float, float):
        """
        Calculate the heat exchanger with the NTU-Method based on the given inputs.

        The flowsheet state can be used to save important variables
        during calculation for later analysis.

        Both return values are used to check if the heat transfer is valid or not.

        Args:
            inputs (Inputs): The inputs for the calculation.
            fs_state (FlowsheetState): The flowsheet state to save important variables.

        Returns:
            Tuple[float, float]:
                error: Error in percentage between the required and calculated heat flow rates.
                dT_min: Minimal temperature difference (can be negative).
        """
        # First we separate the flow:
        Q_sc, Q_lat, Q_sh, state_q0, state_q1 = separate_phases(
            m_flow=self.m_flow,
            med_prop=self.med_prop,
            state_max=self.state_outlet,
            state_min=self.state_inlet,
            p=self.state_outlet.p
        )
        Q = Q_sc + Q_lat + Q_sh

        T_in, T_out, dT, m_flow = inputs.evaporator.get_all_inputs(cp=self.cp_secondary, Q=Q)
        self.m_flow_secondary = m_flow

        # Note: As Q_eva_ntu has to converge to Q_eva (m_ref*delta_h), we can safely
        # calculate the output temperature.
        T_mean = inputs.evaporator.T_in - Q / (self.m_flow_secondary_cp * 2)
        tra_prop_med = self.calc_transport_properties_secondary_medium(T_mean)
        alpha_med_wall = self.calc_alpha_secondary(tra_prop_med)

        # Calculate secondary_medium side temperatures:
        T_sh = inputs.evaporator.T_in - Q_sh / self.m_flow_secondary_cp
        T_sc = T_sh - Q_lat / self.m_flow_secondary_cp
        T_out = T_sc - Q_sc / self.m_flow_secondary_cp

        # 1. Regime: Superheating
        Q_sh_ntu, A_sh = 0, 0
        if not np.isclose(Q_sh, 0) and not np.isclose(self.state_outlet.T, state_q1.T):
            primary_cp = ((self.state_outlet.h - state_q1.h) / (self.state_outlet.T - state_q1.T))
            # Get transport properties:
            tra_prop_ref_eva = self.med_prop.calc_mean_transport_properties(self.state_outlet, state_q1)
            alpha_ref_wall = self.calc_alpha_gas(tra_prop_ref_eva)

            k_sh = self.calc_k(
                alpha_pri=alpha_ref_wall,
                alpha_sec=alpha_med_wall
            )
            Q_sh_ntu, A_sh = ntu.calc_Q_with_available_area(
                heat_exchanger=self,
                Q_required=Q_sh,
                A_available=self.A,
                dT_max=(inputs.evaporator.T_in - state_q1.T),
                k=k_sh,
                m_flow_secondary_cp=self.m_flow_secondary_cp,
                m_flow_primary_cp=self.m_flow * primary_cp,
            )
            logger.debug(f"eva_sh: pri: {round(alpha_ref_wall, 2)} sec: {round(alpha_med_wall, 2)}")

        # 2. Regime: Latent heat exchange
        Q_lat_ntu, A_lat = 0, 0
        if not np.isclose(Q_lat, 0):
            # Refrigerant enters the two-phase zone at the inlet state (or at the bubble point,
            # if the inlet is subcooled)
            state_lat_in = state_q0 if Q_sc > 0 else self.state_inlet
            primary_cp = two_phase_cp(state_q1, state_lat_in, self.consider_glide)
            T_lat_in = state_lat_in.T if self.consider_glide else self.state_inlet.T

            alpha_ref_wall = self.calc_alpha_two_phase(
                state_q0=state_q0,
                state_q1=state_q1,
                fs_state=fs_state,
                inputs=inputs
            )

            k_lat = self.calc_k(
                alpha_pri=alpha_ref_wall,
                alpha_sec=alpha_med_wall
            )
            if Q_sc > 0:
                A_lat = ntu.iterate_area(
                    heat_exchanger=self,
                    m_flow_secondary_cp=self.m_flow_secondary_cp,
                    m_flow_primary_cp=self.m_flow * primary_cp,
                    dT_max=(T_sh - T_lat_in),
                    k=k_lat,
                    Q=Q_lat)
            else:
                A_lat = self.A - A_sh

            # Only use still available area:
            A_lat = min(self.A - A_sh, A_lat)
            Q_lat_ntu = ntu.calc_Q_ntu(
                dT_max=(T_sh - T_lat_in),
                k=k_lat,
                m_flow_secondary_cp=self.m_flow_secondary_cp,
                m_flow_primary_cp=self.m_flow * primary_cp,
                flow_type=self.flow_type,
                A=A_lat
            )
            logger.debug(f"eva_lat: pri: {round(alpha_ref_wall, 2)} sec: {round(alpha_med_wall, 2)}")

        # 3. Regime: Subcooling
        Q_sc_ntu, A_sc = 0, 0
        if not np.isclose(Q_sc, 0) and not np.isclose(state_q0.T, self.state_inlet.T):
            primary_cp = ((state_q0.h - self.state_inlet.h) / (state_q0.T - self.state_inlet.T))
            # Get transport properties:
            tra_prop_ref_eva = self.med_prop.calc_mean_transport_properties(state_q0, self.state_inlet)
            alpha_ref_wall = self.calc_alpha_liquid(tra_prop_ref_eva)

            # Only use still available area:
            A_sc = self.A - A_sh - A_lat

            k_sc = self.calc_k(
                alpha_pri=alpha_ref_wall,
                alpha_sec=alpha_med_wall
            )
            Q_sc_ntu = ntu.calc_Q_ntu(
                dT_max=(T_sc - self.state_inlet.T),
                A=A_sc,
                k=k_sc,
                m_flow_secondary_cp=self.m_flow_secondary_cp,
                m_flow_primary_cp=self.m_flow * primary_cp,
                flow_type=self.flow_type
            )

        Q_ntu = Q_sh_ntu + Q_sc_ntu + Q_lat_ntu
        error = (Q_ntu / Q - 1) * 100
        # Get dT_min
        dT_min_in = inputs.evaporator.T_in - self.state_outlet.T
        dT_min_out = T_out - self.state_inlet.T

        fs_state.set(name="A_eva_sh", value=A_sh, unit="m2",
                     description="Area for superheat heat exchange in evaporator")
        fs_state.set(name="A_eva_lat", value=A_lat, unit="m2",
                     description="Area for latent heat exchange in evaporator")

        return error, min(dT_min_out, dT_min_in)
