import moteus
from moteus_pi3hat import Pi3HatRouter
from robot.low_level_control.utils.get_all_motor_ids import get_all_motor_ids
from robot.low_level_control.create_transport import create_transport


def create_controllers(transport: Pi3HatRouter) -> dict[int, moteus.Controller]:
    """Takes the transport and creates dictionary of controllers where keys are motor ids"""

    # Controlling resolution
    # The resolution of commands, and of returned query data, is controlled by optional constructor arguments to Controller. By default, the commands are all F32, and the query requests a subset of fields as INT16. Here is an example of setting those.
    # 
    # pr = moteus.PositionResolution()
    # pr.position = moteus.INT16
    # pr.velocity = moteus.INT16
    # pr.kp_scale = moteus.F32
    # pr.kd_scale = moteus.F32
    # 
    # qr = moteus.QueryResolution()
    # qr.mode = moteus.INT8
    # qr.position = moteus.F32
    # qr.velocity = moteus.F32
    # qr.torque = moteus.F32
    # 
    # c = moteus.Controller(position_resolution=pr, query_resolution=qr)

    query = moteus.QueryResolution()
    query.position = moteus.F32

    controllers = {
        motor_id: moteus.Controller(
            id=motor_id, transport=transport, query_resolution=query
        )
        for motor_id in get_all_motor_ids()
    }

    return controllers
