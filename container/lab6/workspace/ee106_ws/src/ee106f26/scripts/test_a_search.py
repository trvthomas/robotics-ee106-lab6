from motion_planning import get_path_from_A_star

if __name__ == '__main__':
    start = (0, 0)
    goal = (-5, -2)
    obstacles = []
    path = get_path_from_A_star(start, goal, obstacles)
    print(path)