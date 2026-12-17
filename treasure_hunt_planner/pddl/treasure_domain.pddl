; Experimental Robotics Laboratory - Assignment 2: planned treasure hunt
; Reference domain for PlanSys2 (POPF). Locations: start, a, b, c, d.
;
; MODIFIED copy of treasure_hunt/pddl/treasure_domain.pddl (the original is untouched).
; Change: in move_to, the effect
;     (at start (not (marker_in_view ?r ?from)))
; was removed, because with it the POPF planner shipped with PlanSys2 (ROS 2 Jazzy)
; crashes (core dump while "Constructing lookup tables"), even on the simplest goal.
; The same information is kept outside PDDL: the move_to action executor removes
; (marker_in_view rosbot <from>) from the knowledge base when the robot leaves.
;

(define (domain treasure_hunt)
  (:requirements :strips :typing :durative-actions)

  (:types
    robot
    location
  )

  (:predicates
    (robot_at ?r - robot ?l - location)
    (robot_free ?r - robot)                  ; one action at a time
    (target ?l - location)                   ; a marker is expected in ?l
    (marker_in_view ?r - robot ?l - location) ; the marker in ?l is in the camera view
    (clue_read ?l - location)
    (key_at ?l - location)
    (treasure_at ?l - location)
    (has_key ?r - robot)
    (treasure_found)
  )

  ; navigation towards a location (Nav2 or a go-to-point controller)
  (:durative-action move_to
    :parameters (?r - robot ?from ?to - location)
    :duration (= ?duration 10)
    :condition (and
      (at start (robot_free ?r))
      (at start (robot_at ?r ?from)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at start (not (robot_at ?r ?from)))
      ; (at start (not (marker_in_view ?r ?from)))  removed: crashes POPF, done by the move_to executor
      (at end (robot_at ?r ?to))
      (at end (robot_free ?r)))
  )

  ; rotate in place until the expected marker is detected
  (:durative-action search_marker
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 5)
    :condition (and
      (at start (robot_free ?r))
      (at start (target ?l))
      (over all (robot_at ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (marker_in_view ?r ?l))
      (at end (robot_free ?r)))
  )

  ; call the oracle with the detected marker ID and update the knowledge base
  (:durative-action read_clue
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (and
      (at start (robot_free ?r))
      (over all (robot_at ?r ?l))
      (over all (marker_in_view ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (clue_read ?l))
      (at end (robot_free ?r)))
  )

  (:durative-action pick_key
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (and
      (at start (robot_free ?r))
      (at start (key_at ?l))
      (over all (robot_at ?r ?l))
      (over all (marker_in_view ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (not (key_at ?l)))
      (at end (has_key ?r))
      (at end (robot_free ?r)))
  )

  (:durative-action claim_treasure
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (and
      (at start (robot_free ?r))
      (at start (treasure_at ?l))
      (at start (has_key ?r))
      (over all (robot_at ?r ?l))
      (over all (marker_in_view ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (treasure_found))
      (at end (robot_free ?r)))
  )
)