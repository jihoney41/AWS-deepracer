import math

class PARAMS:
    prev_speed = None
    prev_steering_angle = None
    prev_steps = None
    prev_direction_diff = None

#Define hyperparameter(experience decision required)
turning_degree = 15
turn_point = 4
DIRECTION_THRESHOLD = 20.0
future_point = 2
MAX_speed = 4.0

def reward_function(params):

    # Read input variables
    waypoints = params['waypoints']
    closest_waypoints = params['closest_waypoints']
    heading = params['heading']
    track_width = params['track_width']
    distance_from_center = params['distance_from_center']
    steering_angle = params['steering_angle']
    speed = params['speed']
    allwheel = params['all_wheels_on_track']
    out_track = params['is_offtrack']
    steps = params['steps']

    # 스텝 수가 이전보다 커지지 않았으면 새 주행이므로 이전 기록을 지움
    if PARAMS.prev_steps is not None and steps <= PARAMS.prev_steps:
        PARAMS.prev_speed = None
        PARAMS.prev_steering_angle = None
        PARAMS.prev_direction_diff = None

    # Calculate the direction of the center line based on the closest waypoints
    next_point = waypoints[closest_waypoints[1]]
    prev_point = waypoints[closest_waypoints[0]]

    # Calculate the direction in radians, arctan2(dy, dx), the result is (-pi, pi) in radians
    track_direction = math.atan2(next_point[1] - prev_point[1], next_point[0] - prev_point[0])

    # Convert to degree
    track_direction = math.degrees(track_direction)
    direction_diff = abs(track_direction - heading)
    if direction_diff > 180:
        direction_diff = 360- direction_diff

    # Check if the speed has dropped
    has_speed_dropped = False
    if PARAMS.prev_speed is not None:
        if PARAMS.prev_speed > speed:
            has_speed_dropped = True

    #check if the direction is turning
    # 현재 도로 방향과 turn_point개 앞의 점을 향한 방향의 차이가 크면 커브로 판단
    is_turn_upcoming= False
    # 한 바퀴 도는 트랙은 마지막 점과 0번 점이 같으므로, 끝을 넘어가면 처음으로 이어짐
    after_index = (closest_waypoints[1] + turn_point) % (len(waypoints) - 1)
    after_point = waypoints[after_index]
    next_direction = math.degrees(math.atan2(after_point[1] - next_point[1], after_point[0] - next_point[0]))
    turn_diff = abs(next_direction - track_direction)
    if turn_diff > 180:
        turn_diff = 360 - turn_diff
    if turn_diff > turning_degree:
        is_turn_upcoming = True

    #has the steering angle changed
    has_steering_angle_changed = False
    if PARAMS.prev_steering_angle is not None:
        if not(math.isclose(PARAMS.prev_steering_angle,steering_angle,abs_tol=5)):
            has_steering_angle_changed = True

    #making the heading direction better
    heading_decrease_bonus = 0
    if PARAMS.prev_direction_diff is not None:
        if abs(PARAMS.prev_direction_diff) > abs(direction_diff):
            if abs(direction_diff)<5:
                heading_decrease_bonus = 2
            else:
                heading_decrease_bonus = min(2, abs( PARAMS.prev_direction_diff / direction_diff ))

    #immediate direction
    direction_diff_point=0
    if direction_diff>60:
        direction_diff_point = -1
    if direction_diff <30:
        direction_diff_point = 1

    #direction maintain bonus
    steering_angle_maintain_bonus = 0.5

    if not has_steering_angle_changed:
        if abs(direction_diff) < 20:
            steering_angle_maintain_bonus *= 2
        if abs(direction_diff) < 10:
            steering_angle_maintain_bonus *= 2
    else:
            if PARAMS.prev_direction_diff is not None and abs(PARAMS.prev_direction_diff) > abs(direction_diff):
                steering_angle_maintain_bonus *= 2

    #acceleration_bonus
    acc=0
    if PARAMS.prev_speed is not None and not is_turn_upcoming:
        if(speed>PARAMS.prev_speed):
            # 최대 2점. 정지 상태에서 출발하면 나눌 수 없으므로 바로 2점
            if PARAMS.prev_speed > 0:
                acc = min(2,(speed/PARAMS.prev_speed))
            else:
                acc = 2

    #need center safety
    center_bonus=0
    if is_turn_upcoming is True:
        # 중앙과 도로 끝의 중간보다 더 벗어나되, 네 바퀴가 모두 도로 안에 있을 때
        if distance_from_center>track_width/4 and allwheel is True:
            center_bonus = 2
    else:
        if distance_from_center<track_width/2:
            center_bonus += 2
        if distance_from_center<track_width/4:
            center_bonus += 1

    # line stay bonus
    stay_bonus= 0
    if allwheel is True:
        stay_bonus = 1
    if out_track is True:
        stay_bonus = -20

    #track_prediction function
    f_number=len(waypoints)
    a=closest_waypoints[1]
    b=closest_waypoints[0]

    # 두 점을 모두 future_point칸 앞으로 옮김. 끝을 넘어가면 처음으로 이어짐
    # x = [0,1,2,3,4,5],len(x)=6, 5번 점은 0번 점과 같으므로 5=>0,6=>1
    # calculate next point direction and differ
    a=(a+future_point)%(f_number-1)
    b=(b+future_point)%(f_number-1)

    f_next_point = waypoints[a]
    f_prev_point = waypoints[b]
    f_track_direction = math.atan2(f_next_point[1] - f_prev_point[1], f_next_point[0] - f_prev_point[0])

    f_track_direction = math.degrees(f_track_direction)
    f_direction_diff = abs(f_track_direction - heading)
    if f_direction_diff > 180:
        f_direction_diff = 360 - f_direction_diff

    #reduce differ with next direction. and if it's not corner, make speed up
    prediction_point=0
    if is_turn_upcoming:
        if 10<f_direction_diff<30:
            prediction_point = 2
    else:
        if f_direction_diff<10:
            prediction_point = 2
            if PARAMS.prev_speed is not None:
                if speed>PARAMS.prev_speed:
                    prediction_point += 1

    # Before returning reward, update the variables
    PARAMS.prev_speed = speed
    PARAMS.prev_steering_angle = steering_angle
    PARAMS.prev_direction_diff = direction_diff
    PARAMS.prev_steps = steps
    
    #reward
    reward= (steering_angle_maintain_bonus + acc + heading_decrease_bonus/2 + center_bonus + stay_bonus
             + direction_diff_point + prediction_point + speed)
    return float(reward)
