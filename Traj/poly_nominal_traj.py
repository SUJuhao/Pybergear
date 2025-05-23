import numpy as np


class Piece:
    """ A class representing a piece of a polynomial trajectory in the 3D space. 
    1. The polynomial is defined by its coefficients in the form of a matrix.
    2. CoeffMat is of shape (3, n), where n is the degree of the polynomial.
    3. n is 2*s, s is set as 3 in this project.
    4. pos = mat(-1) + mat(-2)*t + mat(-3)*t^2 + ... + mat(0)*t^(n-1)
    """

    def __init__(self, duration=0.0, coeff_mat: np.ndarray=None):
        self.duration = duration
        self.coeff_mat = np.array(coeff_mat, dtype=np.float64) if coeff_mat is not None else np.zeros((3, 0))
        self.degree = self.get_degree()
        self.dim = self.get_dim()

    def get_dim(self):
        """ Returns the dimension of the polynomial. In 3D space it is 3. """
        return 3

    def get_degree(self):
        """ Returns the degree of the polynomial. """
        return self.coeff_mat.shape[1] - 1

    def get_duration(self):
        return self.duration

    def get_coeff_mat(self):
        return self.coeff_mat

    def get_pos(self, t):
        pos = np.zeros(3)
        tn = 1.0
        for i in range(self.degree, -1, -1):
            pos += tn * self.coeff_mat[:, i]
            tn *= t
        return pos

    def get_vel(self, t):
        vel = np.zeros(3)
        tn = 1.0
        n = 1
        for i in range(self.degree - 1, -1, -1):
            vel += n * tn * self.coeff_mat[:, i]
            tn *= t
            n += 1
        return vel

    def get_acc(self, t):
        acc = np.zeros(3)
        tn = 1.0
        m, n = 1, 2
        for i in range(self.degree - 2, -1, -1):
            acc += m * n * tn * self.coeff_mat[:, i]
            tn *= t
            m += 1
            n += 1
        return acc

    def get_jer(self, t):
        jer = np.zeros(3)
        tn = 1.0
        l, m, n = 1, 2, 3
        for i in range(self.degree - 3, -1, -1):
            jer += l * m * n * tn * self.coeff_mat[:, i]
            tn *= t
            l += 1
            m += 1
            n += 1
        return jer

    def scale_duration(self, scale: float):
        """ Scales the duration of the polynomial by a given factor. """
        assert scale > 0, "Scale factor must be positive."
        self.duration *= scale
        for i in range(self.degree, -1, -1):
            self.coeff_mat[:, i] = self.coeff_mat[:, i] * ((1. / scale) ** (self.degree - i))

    #region compute max
    def normalize_pos_coeff_mat(self):
        n_pos_coeffs_mat = np.zeros_like(self.coeff_mat)
        t = 1.0
        for i in range(self.degree, -1, -1):
            n_pos_coeffs_mat[:, i] = self.coeff_mat[:, i] * t
            t *= self.duration
        return n_pos_coeffs_mat

    def normalize_vel_coeff_mat(self):
        n_vel_coeff_mat = np.zeros((3, self.degree))
        n = 1
        t = self.duration
        for i in range(self.degree - 1, -1, -1):
            n_vel_coeff_mat[:, i] = n * self.coeff_mat[:, i] * t
            t *= self.duration
            n += 1
        return n_vel_coeff_mat

    def normalize_acc_coeff_mat(self):
        n_acc_coeff_mat = np.zeros((3, self.degree - 1))
        n, m = 2, 1
        t = self.duration ** 2
        for i in range(self.degree - 2, -1, -1):
            n_acc_coeff_mat[:, i] = n * m * self.coeff_mat[:, i] * t
            n += 1
            m += 1
            t *= self.duration
        return n_acc_coeff_mat
    #endregion compute max

    def get_piece_points(self, point_num: int = 100):
        """ Returns the trajectory of the piece in different time intervals. """
        pos = np.zeros((point_num, 3))
        vel = np.zeros((point_num, 3))
        acc = np.zeros((point_num, 3))
        jer = np.zeros((point_num, 3))

        for i in range(point_num):
            t = i / (point_num-1.) * self.duration
            _pos = self.get_pos(t)
            _vel = self.get_vel(t)
            _acc = self.get_acc(t)
            _jer = self.get_jer(t)
            pos[i] = _pos
            vel[i] = _vel
            acc[i] = _acc
            jer[i] = _jer
            # print(f"t: {t:.2f}, pos: {_pos}, vel: {_vel}, acc: {_acc}, jer: {_jer}")

        return pos, vel, acc, jer


class Trajectory:
    def __init__(self, durations=None, coeff_mats=None):
        """ A class representing a trajectory composed of multiple pieces. 
        durations: list of durations for each piece (M, )
        coeff_mats: list of coefficient matrices for each piece (M, 3, n)
        """
        self.pieces = []
        if durations is not None and coeff_mats is not None:
            for dur, c_mat in zip(durations, coeff_mats):
                self.pieces.append(Piece(dur, c_mat))

    def get_piece_num(self):
        return len(self.pieces)

    def get_durations(self):
        return np.array([piece.get_duration() for piece in self.pieces])

    def get_total_duration(self):
        return sum(self.get_durations())

    #region list like
    def __getitem__(self, i):
        return self.pieces[i]

    def __setitem__(self, i: int, value: Piece):
        self.pieces[i] = value
    
    def __len__(self):
        return len(self.pieces)
    
    def __iter__(self):
        return iter(self.pieces)

    def clear(self):
        self.pieces.clear()

    def append(self, piece):
        self.pieces.append(piece)
    #endregion list like

    def get_positions(self):
        """ Returns the positions of all pieces at the key points. 
        return postions: (3, M+1), where M is the number of pieces.
        """
        positions = []
        for piece in self.pieces:
            positions.append(piece.get_coeff_mat()[:, -1])
        positions.append(self.pieces[-1].get_pos(self.pieces[-1].get_duration()))
        return np.column_stack(positions)

    def locate_piece_idx(self, t):
        """ Locates the index of the piece that contains the time t. 
        returns:
            idx: index of the piece
            t: relative time in the piece
        """
        for idx, piece in enumerate(self.pieces):
            if t <= piece.get_duration():
                return idx, t
            t -= piece.get_duration()
        # t is larger than the total duration of the trajectory
        # return len(self.pieces) - 1, t + self.pieces[-1].get_duration()
        return len(self.pieces) - 1, self.pieces[-1].get_duration()

    def get_pos(self, t):
        idx, t = self.locate_piece_idx(t)
        return self.pieces[idx].get_pos(t)

    def get_vel(self, t):
        idx, t = self.locate_piece_idx(t)
        return self.pieces[idx].get_vel(t)

    def get_acc(self, t):
        idx, t = self.locate_piece_idx(t)
        return self.pieces[idx].get_acc(t)

    def get_jer(self, t):
        idx, t = self.locate_piece_idx(t)
        return self.pieces[idx].get_jer(t)

    def scale_duration(self, scale: float):
        """ Scales the duration of the trajectory by a given factor. """
        assert scale > 0, "Scale factor must be positive."
        for piece in self.pieces:
            piece.scale_duration(scale)

    def get_traj_points(self, point_num: int = 100):
        """ Returns the trajectory of the piece in different time intervals. """
        traj_points = []
        for piece in self.pieces:
            pos, vel, acc, jer = piece.get_piece_points(point_num)
            traj_points.append((pos, vel, acc, jer))
        return traj_points


if __name__ == "__main__":
    # Test the Piece class
    coeff_mat = np.array([[1, 2, 3, 1, 2, 3], [1, 1, 1, 1, 1, 1], [2, 2, 2, 2, 2, 2]])
    duration = 2.0
    piece = Piece(duration=duration, coeff_mat=coeff_mat)
    # piece.scale_duration(2.0)
    # print("Duration:", piece.get_duration())
    # print("coeff_mat:\n", piece.get_coeff_mat())
    print("Position at t=1:", piece.get_pos(1))
    print("Velocity at t=1:", piece.get_vel(1))
    # print("Acceleration at t=1:", piece.get_acc(1))
    # print("Jerk at t=1:", piece.get_jer(1))

    # Test the Trajectory class
    coeff_mats = [np.array([[1, 2, 3, 1, 2, 3], [1, 1, 1, 1, 1, 1], [2, 2, 2, 2, 2, 2]]),
                  np.array([[1, 2, 3, 1, 2, 3], [1, 1, 1, 1, 1, 1], [2, 2, 2, 2, 2, 2]])]
    durations  = [2.0, 3.0]
    traj = Trajectory(durations=durations, coeff_mats=coeff_mats)
    # print("Total Duration:", traj.get_total_duration())
    # print("Positions:\n", traj.get_positions())
    # print("durations:", traj.get_durations())
    # print(traj.locate_piece_idx(4.7))
    print(traj.get_pos(3))
    print(traj.get_vel(3))

