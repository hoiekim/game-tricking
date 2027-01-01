# What the movement has to do

One entry per scene of the motion guard (`cargo motion-guard`, see `docs/MOTION_GUARD.md`). The words are for whoever watches the videos, the limits are what the guard checks by itself. A later wish replaces an earlier one: change the entry when the wish changes.

Each entry starts with the scene's id. A limit is written `number min..max`, `number >= min`, `number <= max` or `number = value`. The numbers and their units are listed in `examples/motion_guard/measure.rs`.

## Standing and running

### stand: Standing still
- **Wanted:** The character stands upright and calm, breathing, with both feet flat on the floor.
- **Look for:** Swaying, bouncing, feet sliding or sinking, arms held stiffly away from the body.
- **Limits:** `sway <= 2`, `most_tilt <= 6`, `into_floor <= 2`
- **Asked:** From the start of the project.

### jog: Jogging straight ahead
- **Wanted:** The same motion as the recorded jog: the whole body leans forward as one line, the back rounds forward, a small hop between steps, each hand forward with the opposite foot.
- **Look for:** A straight or backward-arched back, a sitting crouch, feet sliding under the body, hips lowest at the wrong moment (they belong lowest just after landing and highest at push-off), arms out of step.
- **Limits:** `trunk_lean 8..16`, `worst_back_curve >= 0`, `leg_lean >= 6`, `ground_time 0.27..0.37`, `air_time 0.05..0.12`, `steps_per_s 2.4..2.8`, `ankle_lift 18..32`, `hip_bounce 5..10`, `arm_leg_sync >= 0.6`, `limb_gap >= -3`
- **Asked:** Dec 23 and 24, 2026. Approved by Hoie on Dec 24, 2026.

### sprint: Sprinting straight ahead
- **Wanted:** The same motion as the recorded sprint: a strong forward lean, the back rounded forward, the heel kicked up high behind, short contacts with a short flight between them.
- **Look for:** An upright or backward-arched trunk, floating too long between steps, a foot that hovers or slides, hands out of step with the opposite foot.
- **Limits:** `trunk_lean 20..34`, `worst_back_curve >= 5`, `leg_lean >= 8`, `ground_time 0.15..0.23`, `air_time 0.05..0.11`, `steps_per_s 3.5..4`, `ankle_lift 42..70`, `hip_bounce <= 8`, `arm_leg_sync >= 0.55`, `limb_gap >= -3`
- **Asked:** Dec 23 and 24, 2026. Approved by Hoie on Dec 24, 2026.

### start-stop: Setting off and stopping
- **Wanted:** From standing into a sprint and back to standing, leaning into the start and settling upright without a stumble.
- **Look for:** Feet that jump to a new place, a trunk that folds or whips back, small steps on the spot after the stop.
- **Limits:** `top_speed >= 5.5`, `time_to_run <= 0.8`, `stop_time <= 1.2`, `trunk_bend <= 35`, `end_tilt <= 5`, `fell = 0`
- **Asked:** Dec 23, 2026.

## Turning

### turn-small-jog: A small turn while jogging
- **Wanted:** A turn of 20 degrees changes the direction and little else: the jog goes on, the trunk hardly bends.
- **Look for:** The turning-round motion starting for a small correction, a trunk that dips or twists.
- **Limits:** `trunk_bend <= 20`, `lowest_speed >= 1.3`, `turn_time <= 0.5`, `fell = 0`
- **Asked:** Dec 24, 2026.

### turn-90-jog: A right angle while jogging
- **Wanted:** The character slows a little, turns over a planted foot and jogs on in the new direction.
- **Look for:** Ankles or knees turning further than a joint can, a planted foot spinning on the floor, legs passing through each other.
- **Limits:** `trunk_bend <= 26`, `fastest_foot <= 11`, `turn_time <= 0.9`, `fell = 0`
- **Asked:** Dec 23, 2026.

### turn-180-jog: Turning back while jogging
- **Wanted:** The character brakes, turns round over its feet and sets off the other way, upright all the while.
- **Look for:** Feet that whip round, twisted ankles, a trunk that folds into a crouch.
- **Limits:** `trunk_bend <= 28`, `turn_time <= 1.2`, `fell = 0`
- **Asked:** Dec 23, 2026.

### turn-90-sprint: A right angle at full speed
- **Wanted:** A sprinter curves into the new direction over several strides, the whole body leaning into the curve from the feet up.
- **Look for:** Legs whipping round to the new direction, a body that faces the new way while it still slides the old way, only the upper body leaning.
- **Limits:** `path_time 0.7..2`, `lowest_speed >= 3`, `trunk_bend <= 36`, `fastest_foot <= 16`, `fell = 0`
- **Asked:** Dec 24, 2026.

### turn-180-sprint: Turning back at full speed
- **Wanted:** A tight curve back at speed, staying upright, not a fold into a crouch.
- **Look for:** The same as for the right angle at full speed, and the trunk folding down in the middle of the turn.
- **Limits:** `path_time 1.2..3`, `trunk_bend <= 36`, `fastest_foot <= 16`, `fell = 0`
- **Asked:** Dec 24, 2026.

### curve-jog: Jogging round a curve
- **Wanted:** The whole body leans into the curve: planted leg, hips and back.
- **Look for:** Upright legs under a leaning upper body, a lean away from the curve.
- **Limits:** `legs_lean_in 5..13`, `hips_lean_in >= 3`, `back_lean_in >= 2`, `trunk_lean 8..16`
- **Asked:** Dec 24, 2026.

### curve-sprint: Sprinting round a curve
- **Wanted:** The whole body leans into the curve, more than in a jog: the planted leg most, then hips and back.
- **Look for:** Upright legs under a leaning upper body, a lean away from the curve.
- **Limits:** `legs_lean_in 14..28`, `hips_lean_in >= 8`, `back_lean_in >= 4`, `trunk_lean 20..34`
- **Asked:** Dec 24, 2026.

## Jumping

### jump-standing: A jump from standing
- **Wanted:** The character crouches first, jumps, and lands on both feet with bending knees.
- **Look for:** Taking off without a crouch, a stiff landing, bracing for a fall on the way up.
- **Limits:** `crouch >= 10`, `rise 50..110`, `braced_going_up = 0`, `landing_tilt <= 15`, `fell = 0`, `falls_at 13.5..15.5`, `off_free_fall <= 1.5`
- **Asked:** Dec 23 and 24, 2026.

### jump-running: A jump from a run
- **Wanted:** The jump keeps the speed of the run, and the character lands running.
- **Look for:** A stop before or after the jump, a stumble, bracing for a fall on the way up.
- **Limits:** `rise 40..120`, `braced_going_up = 0`, `fell = 0`, `falls_at 13.5..15.5`, `off_free_fall <= 1.5`
- **Asked:** Dec 23 and 24, 2026, as for the jump from standing.

### push-midair: Pushing with no ground under the feet
- **Wanted:** The body twitches a little and keeps falling. It doesn't jump.
- **Look for:** Any rise, a change of direction, a spin that starts in the air.
- **Limits:** `rise <= 1`, `most_tilt <= 20`, `fell = 0`
- **Asked:** Dec 23, 2026.

### push-after-bend: Pushing with the bend held and finished
- **Wanted:** A small hop up and back down, without any rotation.
- **Look for:** A flip or any turning in the air that nothing explains.
- **Limits:** `rise 5..60`, `most_tilt <= 95`, `fell = 0`
- **Asked:** Dec 23, 2026.

## Landing

### landing-clean: Off the container onto the feet
- **Wanted:** The character steps off the container, falls 1.5 m and lands on its feet with bending knees. No falling mode.
- **Look for:** Bracing or falling after an upright landing, limbs that jump to another place at the edge or at touchdown.
- **Limits:** `fell = 0`, `braced_going_up = 0`, `landing_tilt <= 20`, `end_tilt <= 6`, `worst_jolt <= 40`
- **Asked:** Dec 24, 2026.

### landing-shaky: A landing that can be saved
- **Wanted:** Landing a little off balance, the character catches itself: steps, arms out, trunk back over the feet by its own effort.
- **Look for:** The body gliding upright by itself with still feet, or falling although a step would have saved it.
- **Limits:** `fell = 0`, `righted_from <= 25`, `end_tilt <= 8`
- **Asked:** Dec 24, 2026.

### landing-failed: A landing that can't be saved
- **Wanted:** With the feet far from under the body, the character falls right after touching down.
- **Look for:** An invisible force that stands the body up. Only a get up may do that.
- **Limits:** `fell = 1`, `righted_from <= 25`
- **Asked:** Dec 24, 2026.

## Falling and getting up

### fall-short-backflip: A backflip that runs out of height
- **Wanted:** The character opens out of the flip, looks at the ground and reaches for it with hands and feet. After the impact the body goes limp, its parts bounce separately, and it lies still.
- **Look for:** A face turned away from the ground, arms that stay tucked, a body that bounces as one block, limbs left standing in the air.
- **Limits:** `fell = 1`, `braced_going_up = 0`, `brace_time >= 0.1`, `rest_speed <= 0.5`, `lying_height <= 30`, `into_floor <= 5`
- **Asked:** Dec 23 and 24, 2026. Dec 30, 2026: awake "until they actually fall. But when they fall they should just lay on the ground."

### fall-trip: Tripping off a ledge
- **Wanted:** Falling face first, the character throws hands at the ground and looks at it, then goes limp on impact.
- **Look for:** Hands that arrive after the head, a head turned away, a body that stays stiff on the floor.
- **Limits:** `fell = 1`, `brace_time >= 0.1`, `hand_height <= 45`, `rest_speed <= 0.5`, `lying_height <= 30`, `into_floor <= 5`
- **Asked:** Dec 23 and 24, 2026, as for the short backflip.

### fall-high: A fall from 6 m
- **Wanted:** Too high to land: the character sees it coming on the way down, reaches for the ground, and collapses on impact instead of landing.
- **Look for:** A landing that legs could never absorb, no reaction before the impact.
- **Limits:** `fell = 1`, `brace_time >= 0.2`, `rest_speed <= 0.5`, `lying_height <= 30`, `into_floor <= 5`
- **Asked:** Dec 24, 2026.

### getup-back: Getting up from the back
- **Wanted:** Getting up the way people do: gathering the limbs, turning, pushing off hands and knees, standing up.
- **Look for:** Gliding or floating up, feet or hands sliding under the weight, parts sinking into the floor, a jump where one motion passes into the next.
- **Limits:** `get_up_time 2..6`, `end_tilt <= 6`, `lying_height >= 80`, `worst_jolt <= 9`, `into_floor <= 7`
- **Asked:** Dec 24, 2026. Approved by Hoie on Dec 24, 2026, before the work on falling.

### getup-front: Getting up from the front
- **Wanted:** The same from lying on the front: up on hands and knees, one foot under the body, standing up.
- **Look for:** The same as from the back.
- **Limits:** `get_up_time 2..6`, `end_tilt <= 6`, `lying_height >= 80`, `worst_jolt <= 9`, `into_floor <= 7`
- **Asked:** Dec 24, 2026. Approved by Hoie on Dec 24, 2026, before the work on falling.

### getup-side: Getting up from the side
- **Wanted:** The same from lying on the side.
- **Look for:** The same as from the back.
- **Limits:** `get_up_time 2..6`, `end_tilt <= 6`, `lying_height >= 80`, `worst_jolt <= 9`, `into_floor <= 7`
- **Asked:** Dec 24, 2026. Approved by Hoie on Dec 24, 2026, before the work on falling.

## Tricks

### cart-full: Cart-Full
- **Wanted:** A cartwheel over straight arms (no foot slide on entry) with a light push off the hands snapping onto both feet, an explosive two-foot jump into a full twist with arms wrapped and legs together, and a landing on the feet looking down with forward spine bend.
- **Look for:** Hands that shake or slide on the floor, feet sliding on entry, a big rocket jump straight off the hands instead of off both feet, legs or knees that snap to another pose, a twist that starts or stops in mid-air without a cause, a dangling head on landing, being stood up after a crooked landing, a jump much higher than a person's, a landing bolt upright.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 210`, `twist >= 165`, `braced_going_up = 0`, `peak 1.5..2.0`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Like a person:** `hands_time 0.2`, `split 40`, `legs_down 20`, `elbows_give 35`, `snap_time 0.08`, `snap_fold 30`, `one_foot_first 0.05`, `both_feet_time 0.06`, `legs_apart 20`, `hands_to_chest 10`, `twisted_quarter 50`, `twisted_half 70`, `twisted_three_quarters 70`, `twisted_whole 60`, `arms_up 35`, `take_off_lean 15`, `air_time 0.12`, `hips_rise 20`, `tuck_hips 40`, `tuck_knees 30`, `turned_half 40`, `touchdown_lean 35`, `landing_knee 30`, `arms_after 30`, `pose_hands 15`, `pose_air 18`, `pose_landing 25`
- **Asked:** Dec 24, 2026; updated Dec 25, 2026 (light hand push, explosive jump off both feet). Dec 28, 2026: a lower jump, and the landing bent forward. Dec 31, 2026: both arms gathered close at the side the head turns to.

### cart-front: Cart-front
- **Wanted:** The cartwheel, the push and the jump of the Cart-Full, with a tap of the head and then a tuck: half way round to the side of the head as it jumps off, the back straight or slightly bent forward, until it looks ahead, only then forward over in a tuck as tight as a person's, and down on the feet facing the way of the run, chest forward.
- **Look for:** A back arched backward before the tuck, hands that shake or slide on the floor, a tuck that closes before the half turn is done, a twist that starts or stops in mid-air without a cause, more than half a turn, a landing to the side or backward, legs that open too late, a jump much higher than a person's.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 400`, `twist 150..330`, `braced_going_up = 0`, `peak 1.5..2.0`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Asked:** Dec 28, 2026: after the push only what the player holds, tuck alone for a cart-front. Dec 29, 2026: the half turn first, looking ahead, and then the tuck. A brief turn of the head, let go of, starts it. The same day: no arched back going into the tuck, and hands that stay still on the floor.

### cart-front-bent: Cart-front, bent
- **Wanted:** The same cart-front, with the back bent as well as the tuck: the same throw in a tighter ball, so it is over sooner, kicks out and waits for the floor.
- **Look for:** A back arched backward before the tuck, all that is said of the cart-front, and turning over too far.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 400`, `twist 150..330`, `braced_going_up = 0`, `peak 1.5..2.0`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Asked:** Dec 28, 2026: bend and tuck should be an even faster front.

### cartwheel-jump: Cartwheel and a jump
- **Wanted:** The same push with no key after it: a jump off both feet, facing back, without a flip or a twist, and down on both feet with the knees bent to about a right angle.
- **Look for:** Any flip or twist, a landing on one leg or on stiff legs, a step to catch it.
- **Limits:** `recognised = 1`, `fell = 0`, `flip <= 300`, `twist <= 150`, `braced_going_up = 0`, `peak 1.3..1.8`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Asked:** Dec 28, 2026: the push alone must not start a twist. Dec 29, 2026: only as high as the momentum left allows. After a stop there is at most a small hop.

### corkscrew: Corkscrew
- **Wanted:** A last step onto the leg that stays down, with the other one far behind, the trunk leaning in and the arms back. Off that leg with a swinging kick, over backward while twisting once round, arms wrapped, no higher than a person goes, folded until the feet come down, and onto the feet with the trunk bent over them.
- **Look for:** Standing upright on closed legs before the kick, leaving the floor off both feet or out of a deep crouch, a twist without a flip or a flip without a twist, arms or a leg that only come up once the body is in the air, arms that open early, lying flat with arms and legs wide before the landing, a trunk that is upright again as soon as the feet are down, being stood up after a crooked landing.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 200`, `twist >= 220`, `braced_going_up = 0`, `peak 1.3..1.8`, `righted_from <= 50`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Like a person:** `wind_up_knee 25`, `arms_back 35`, `arms_up 35`, `take_off_lean 20`, `kick_from 20`, `kick_arm 20`, `lean_in 12`, `sinks 10`, `kick_knee 8`, `kick_foot 4`, `air_time 0.12`, `early_fold 20`, `tuck_hips 40`, `tuck_knees 30`, `elbows_out 25`, `turned_quarter 25`, `turned_half 30`, `turned_three_quarters 35`, `touchdown_lean 45`, `landing_knee 25`, `arms_after 25`, `pose_wind_up 18`, `pose_start 20`, `pose_air 20`, `pose_landing 27`
- **Asked:** Dec 24, 2026: named for the guard. Dec 28, 2026: jump lower, and land while bent over (so it may stand up out of a deeper bend, `righted_from`). Dec 29, 2026: one leg kicks up at take-off while the other one stands (`sinks`, `kick_knee`, `kick_foot`). The same day: step into the kick, left foot down and right foot behind, leaning forward a little, arms back (`kick_from`, `lean_in`, `kick_arm`, `pose_start`). Dec 31, 2026: driven by the keys and physics, so the script lets go of the tuck and the head when it has to open. The same day: both arms gathered close at the side the head turns to.

### front-flip: Front flip
- **Wanted:** Out of a run, forward over in a tuck, opening in time to land on the feet.
- **Look for:** A tuck that opens too late, a rotation that stops or speeds up by itself, being stood up after a crooked landing, a jump much higher than a person's.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 210`, `braced_going_up = 0`, `peak 1.3..1.8`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Like a person:** `wind_up_knee 20`, `arms_back 30`, `arms_up 30`, `take_off_lean 15`, `air_time 0.12`, `hips_rise 20`, `tuck_hips 40`, `tuck_knees 25`, `turned_quarter 25`, `turned_half 30`, `turned_three_quarters 35`, `touchdown_lean 45`, `landing_knee 25`, `pose_wind_up 15`, `pose_air 20`, `pose_landing 27`
- **Asked:** Dec 24, 2026: named for the guard. Dec 28, 2026: the jump was far too high, so about a person's height. Dec 30, 2026: driven by the keys and physics, so the script lets go of the tuck when it has to open.

### back-flip: Back flip
- **Wanted:** From standing: arms up, an arched take-off, backward over in a tuck, and down on the feet.
- **Look for:** Feet that sink into the floor on landing, a rotation that stops or speeds up by itself, hips that stay straight after take-off, elbows out to the sides while upside down, a trunk that snaps upright just before touchdown, arms that swing up behind the body after landing, being stood up after a crooked landing.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 210`, `braced_going_up = 0`, `peak 1.6..2.6`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Like a person:** `wind_up_knee 20`, `arms_back 30`, `arms_up 30`, `take_off_lean 15`, `air_time 0.12`, `hips_rise 20`, `tuck_hips 40`, `tuck_knees 25`, `turned_quarter 25`, `turned_half 30`, `turned_three_quarters 35`, `touchdown_lean 45`, `landing_knee 25`, `early_fold 20`, `elbows_out 25`, `late_unfold 30`, `arms_after 25`, `pose_wind_up 15`, `pose_air 20`, `pose_landing 27`
- **Asked:** Dec 24, 2026: named for the guard. Dec 30, 2026: driven by the keys and physics, so the script lets go of the tuck when it has to open.

### side-flip: Side flip
- **Wanted:** Out of a run, sideways over in a tuck, and down on the feet.
- **Look for:** The same as for the front flip. Standing upright at take-off, both feet leaving together, arms and legs flying out like a star before the floor is in sight.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 210`, `braced_going_up = 0`, `peak 1.4..2.6`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Like a person:** `wind_up_knee 20`, `take_off_tip 20`, `feet_apart 30`, `hips_rise 20`, `tuck_hips 40`, `tuck_knees 25`, `elbows_out 25`, `flipped_quarter 30`, `flipped_half 35`, `flipped_three_quarters 40`, `stays_folded 25`, `landing_knee 25`, `pose_wind_up 20`, `pose_air 20`, `pose_landing 27`
- **Asked:** Included because the game has it.

### butterfly-twist: Butterfly twist
- **Wanted:** Out of a run a wide step onto one leg, side on. The chest dips and swings round level, the back leg swings up behind, and the body jumps off the front leg, no higher than a person goes. A full twist with the body close to level, the arms wrapped and the leg it jumped off folded (knee below the hips and bent to 60 to 80 degrees, foot close to the seat), and down on the leg it jumped off, bent over, with the other leg still up behind. The body turns on over that foot, the other foot comes down while it still turns, and then the turn fades.
- **Look for:** Going over head first instead of level (that is a corkscrew), a jump with the chest up that tips over later, leaving the floor off both feet, a hand that touches the floor before the jump, arms that open early, standing up in the air, a landing on both feet with the trunk upright, a turn that stops dead as the first foot lands.
- **Limits:** `recognised = 1`, `fell = 0`, `twist >= 220`, `braced_going_up = 0`, `peak 1.3..1.8`, `righted_from <= 35`, `into_floor <= 10`, `falls_at 13.5..17`, `off_free_fall <= 3`
- **Like a person:** `wind_up_knee 25`, `take_off_lean 20`, `tuck_knees 30`, `elbows_out 25`, `pose_wind_up 18`
- **Asked:** Included because the game has it. Dec 29, 2026: move like the person in a clip of a real one, which may be looked at but not kept here. Dec 31, 2026: driven by the keys and physics, so the script lets go of the tuck and the head when it has to open, and the arms gather at the side the head turns to. Later that day: the left knee below the hips, the foot closer to the seat and the knee at 60 to 80 degrees, the right one when it turns the other way. And no stumble after a well timed one. Jan 1, 2027: the second foot lands while the whole body is still turning.

### wall-kick-flip: Wall-kick flip
- **Wanted:** A jump at the wall, a kick off it, backward over in a tuck, and down on the feet.
- **Look for:** Passing through the wall, a kick without touching it, being stood up after a crooked landing.
- **Limits:** `recognised = 1`, `fell = 0`, `flip >= 165`, `braced_going_up = 0`, `righted_from <= 35`, `into_floor <= 10`
- **Asked:** Included because the game has it.

### speed-vault: Speed vault
- **Wanted:** Over the crate with a hand on it and the legs passing at the side, without slowing down much. Only what the hands and feet push lifts the body: nothing pulls it up to stand on the crate.
- **Look for:** Limbs through the crate, a body that rises to its feet on top without pushing itself up, a stop up there, a stumble behind it.
- **Limits:** `recognised = 1`, `fell = 0`, `lowest_speed >= 1.5`, `end_tilt <= 32`, `second_rise <= 5`
- **Asked:** Included because the game has it; the lift on Dec 24, 2026.

### safety-roll: Safety roll
- **Wanted:** Landing from a jump at speed into a roll over the shoulder, and up into the run again.
- **Look for:** A roll over the top of the head, a stop on the floor, being lifted up instead of rolling up.
- **Limits:** `recognised = 1`, `fell = 0`, `lowest_speed >= 1.5`, `end_tilt <= 35`
- **Asked:** Included because the game has it.

## Obstacles

### wall-walk: Walking up to a wall
- **Wanted:** The character stops within reach, lets its legs be, and catches itself with its hands on the wall.
- **Look for:** Legs that keep walking, hands that float in front of the wall, go into it or slide on it, a body that shakes or leans through.
- **Limits:** `fell = 0`, `balance_time = 0`, `end_speed <= 0.1`, `end_tilt <= 12`, `into_obstacle <= 5`, `into_floor <= 5`
- **Asked:** Dec 24, 2026: "the character should not move the legs and instead catch itself with hand on the wall" within 30 degrees of straight at it.

### wall-slant-walk: Walking up to a wall, 20 degrees off
- **Wanted:** The same as straight on: it stops with a hand on the wall.
- **Look for:** Sliding sideways along the wall while the legs walk forward.
- **Limits:** `fell = 0`, `balance_time = 0`, `end_speed <= 0.1`, `sideways <= 8`, `into_obstacle <= 5`
- **Asked:** Dec 24, 2026, as above.

### wall-along-jog: Jogging at a wall at 45 degrees
- **Wanted:** The character turns to run along the wall, in the direction it was already heading.
- **Look for:** A body that slides one way while the legs run another, a shoulder in the wall, turning back and forth.
- **Limits:** `fell = 0`, `balance_time = 0`, `end_speed >= 1.8`, `sideways <= 8`, `into_obstacle <= 5`
- **Asked:** Dec 24, 2026: "the character should turn toward the sheer direction of the wall."

### wall-hit-jog: Jogging into a wall
- **Wanted:** The hands come up, the wall stops the body, and it takes a step or two to find its balance.
- **Look for:** Stopping as if by magic, no give in arms and trunk, limbs in the wall.
- **Limits:** `fell = 0`, `balance_time >= 0.1`, `end_speed <= 0.3`, `into_obstacle <= 12`
- **Asked:** Dec 24, 2026: "the physics should executed causing the character to collide, pushed off, or trip into falling or stumbling."

### wall-hit-sprint: Sprinting into a wall
- **Wanted:** It bounces off the wall, staggers back a step or two and falls onto its back.
- **Look for:** Standing up again, sinking down at the foot of the wall, squatting and rising by itself, being pushed without a contact, a head that lands first.
- **Limits:** `fell = 1`, `chest_from_up <= 45`, `end_speed <= 0.5`, `into_obstacle <= 15`, `into_floor <= 8`
- **Asked:** Dec 24, 2026: a sprint into an obstacle bounces back and ends in a fall.

### crate-hit-sprint: Sprinting into the crate
- **Wanted:** The hips stop at the crate and the chest goes on for a moment. Then it bounces off, staggers back a step or two and falls onto its back, hips first.
- **Look for:** Gliding up onto the crate, legs through it, standing up again, sinking down at its foot, squatting and rising by itself, being pushed without a contact.
- **Limits:** `fell = 1`, `chest_from_up <= 45`, `end_speed <= 0.5`, `into_obstacle <= 15`, `into_floor <= 8`
- **Asked:** Dec 24, 2026: a sprint into an obstacle bounces back and ends in a fall.

### trip-pallets-jog: Tripping over a stack of pallets
- **Wanted:** A leg catches on the stack, the body goes over it with the hands thrown forward, and lies there.
- **Look for:** Stepping up as if the stack weren't there, hands that stay back or let go early, a trunk that jerks upright, a head that lands first.
- **Limits:** `fell = 1`, `into_obstacle <= 12`, `into_floor <= 8`
- **Asked:** Dec 24, 2026, as above.

### step-pallet-walk: Walking over a pallet
- **Wanted:** The character lifts each foot onto the pallet, crosses it and steps down again, without breaking its walk.
- **Look for:** A foot on the edge or through it, a stumble or a fall, a body that floats up instead of stepping.
- **Limits:** `fell = 0`, `balance_time = 0`, `end_speed >= 0.8`, `end_tilt <= 20`, `into_obstacle <= 5`
- **Asked:** Dec 24, 2026: tripping is for running into something, so a walk goes over it.

## Camera

### camera-side-key: Steering to the side
- **Wanted:** A run to the side turns the character, and the camera swings round behind them and stays there.
- **Look for:** A camera that keeps looking the old way, that swings back and forth, or that spins the run round and round.
- **Limits:** `camera_time <= 2.5`, `camera_off <= 12`, `camera_back <= 3`, `camera_rate <= 140`
- **Asked:** Dec 24, 2026.

### camera-inverted-back-flip: Inverted camera in a back flip
- **Wanted:** With the inverted camera on, the picture turns over once with the body, one way round, and is upright again for the landing.
- **Look for:** The picture tilting back and forth as if it couldn't decide, or ending crooked.
- **Limits:** `camera_reversals = 0`, `camera_rolled 355..365`, `camera_rate <= 470`
- **Asked:** Dec 24, 2026.

### camera-inverted-cart-full: Inverted camera in a Cart-Full
- **Wanted:** Through the cartwheel handstand, the upright two-foot punch, and the airborne full twist: over twice, one way round, and upright again for the landing.
- **Look for:** The same as in the back flip.
- **Limits:** `camera_reversals = 0`, `camera_rolled 715..725`, `camera_rate <= 470`
- **Asked:** Dec 24, 2026; updated Dec 25, 2026 (two-foot Cart-Full goes inverted twice: cartwheel + full twist).
