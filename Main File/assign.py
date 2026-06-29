import numpy as np
from scipy.optimize import linprog
import pandas as pd
from evader import evader
from pursuer import pursuer
import matplotlib.pyplot as plt
import gogoal
from ev3_send_val import *
import initialise_game

class assignment:
    def __init__(self, pursuer_position, evader_position, target_position, speed, pur_sp, eva_sp):

        self.pur_pos = np.array(pursuer_position)   # (n, 2)
        self.eva_pos = np.array(evader_position)    # (m, 2)
        self.n = len(self.pur_pos)                  # number of pursuers
        self.m = len(self.eva_pos)                  # number of evaders
        self.pur_sp = pur_sp                        # (n, 1)
        self.eva_sp = eva_sp                        # (m, 1)
        self.mpn = self.m + self.n
        self.mn  = self.m * self.n
        self.cost = np.zeros([self.mn, self.mpn])
        self.tolerance = 5
        self.timestep  = 0.1
        self.target    = target_position
        self.val       = np.zeros([self.m, self.n])  # (m, n)
        self.B         = np.zeros([self.m, self.n])  # (m, n)
        self.assigned  = None

        # BUG 1 FIX: alpha must be (m, n) — one ratio per (evader i, pursuer j) pair.
        # eva_sp is (m,1), pur_sp is (n,1).
        # Reshape so broadcasting gives (m, n).
        self.alpha = self.eva_sp.reshape(self.m, 1) / self.pur_sp.reshape(1, self.n)  # (m, n)

        self.pursuers = [None] * self.n
        self.evaders  = [None] * self.m

        for i in range(self.n):
            self.pursuers[i] = pursuer(self.pur_pos[i, :].T, self.pur_sp[i], i)

        for j in range(self.m):
            self.evaders[j] = evader(self.eva_pos[j, :].T, self.eva_sp[j], j)

    # ── Barrier region ────────────────────────────────────────────────────────
    def barrier_region(self):
        # BUG 5 FIX: ||x||^2 = sum(x^2), not norm(x*x).
        # np.linalg.norm(x*x, 2, 1) is the L2 norm of the squared components — wrong.
        nes = np.sum(self.eva_pos ** 2, axis=1)  # (m,)  = ||xe_j||^2
        nps = np.sum(self.pur_pos ** 2, axis=1)  # (n,)  = ||xp_i||^2

        # B[j, i] = ||xe_j||^2 - alpha[j,i]^2 * ||xp_i||^2
        # nes[:, None] → (m, 1);  nps[None, :] → (1, n);  alpha**2 → (m, n)
        self.B = nes[:, None] - (self.alpha ** 2) * nps[None, :]  # (m, n)

    # ── Value matrix ──────────────────────────────────────────────────────────
    def val_mat(self):
        nps = np.sum(self.pur_pos ** 2, axis=1)  # (n,)
        nes = np.sum(self.eva_pos ** 2, axis=1)  # (m,)

        psh = self.pur_pos.shape   # (n, 2)
        esh = self.eva_pos.shape   # (m, 2)

        # dist1[i, j] = ||xp_i - xe_j||   shape: (n, m)
        dist1 = np.sqrt(np.sum(
            (self.pur_pos[:, None, :] - self.eva_pos[None, :, :]) ** 2,
            axis=2))                                                   # (n, m)

        # v1[j, i] — used when alpha == 1
        # 0.5 * (||xe_j||^2 - ||xp_i||^2 / dist(xp_i, xe_j))
        v1 = 0.5 * (nes[None, :] - nps[:, None] / np.maximum(dist1, 1e-9)).T  # (m, n)

        # difference[j, i, :] = xe_j - xp_i
        difference = self.eva_pos[:, None, :] - self.pur_pos[None, :, :]  # (m, n, 2)
        dist2 = np.sqrt(np.sum(difference ** 2, axis=2))                  # (m, n)

        alphasq      = self.alpha ** 2                  # (m, n)
        alpha_factor = self.alpha / (1 - alphasq)       # (m, n)

        # BUG 2 FIX: first_term must stay (m, n).
        # Original code used np.sqrt(np.sum(...)) with no axis= → collapsed to scalar.
        # Correct: sum only over the spatial axis (axis=2).
        #
        # cap[j, i, :] = xe_j - alpha[j,i]^2 * xp_i
        cap = (self.eva_pos[:, None, :]                          # (m, 1, 2)
               - alphasq[:, :, None] * self.pur_pos[None, :, :])  # (m, n, 2)
        first_term  = np.sqrt(np.sum(cap ** 2, axis=2))           # (m, n)
        second_term = alpha_factor * dist2                         # (m, n)
        v2 = first_term - second_term                              # (m, n)

        # v3[j, i] — used when B < 0
        v3 = -np.sqrt(nps[None, :]) + np.sqrt(nes[:, None]) / self.alpha  # (m, n)

        # Index masks — all shape (m, n)
        idx1 = (self.B >= 0) & (self.alpha == 1)
        idx2 = (self.B >= 0) & (self.alpha <  1)
        idx3 = (self.B <  0) & (self.alpha <= 1)

        self.val = idx1 * v1 + idx2 * v2 + idx3 * v3  # (m, n)

        idx    = (self.B >= 0) & (self.alpha <= 1)
        self.a = idx.astype(float) * self.val          # (m, n)

        # BUG 4 FIX: removed hardcoded print(self.a[1]) which crashes when m == 1.
        print("Value matrix a:\n", self.a)

        self.linporgram()

    # ── Linear program ────────────────────────────────────────────────────────
    def linporgram(self):
        # BUG 3 FIX: the original code extracted only f[0] and f[2], i.e. it
        # hardcoded a 2-element objective valid only for the 2v1 case.
        # Fix: use the entire flattened value matrix as the objective vector.
        #
        # Convention: flatten self.a.T so the variable ordering matches the
        # constraint matrix A built below.
        # x_flat[i*m + j] corresponds to assignment variable x[j, i]
        # (evader j assigned to pursuer i).

        f = self.a.T.flatten()  # (n*m,) — full objective, not just 2 elements

        b = np.ones([self.mpn, 1])
        A = np.zeros([self.mpn, self.mn])

        # Each pursuer assigned to at most 1 evader: rows 0..n-1
        A[:self.n, :] = np.tile(np.eye(self.n), (1, self.m))

        # Each evader assigned to at most 1 pursuer: rows n..n+m-1
        row_indices      = np.arange(self.n, self.n + self.m)
        col_start_indices = (row_indices - self.n) * self.n
        col_indices      = np.arange(self.n) + col_start_indices[:, np.newaxis]
        A[row_indices[:, np.newaxis], col_indices] = 1

        bounds = [(0, None)] * self.mn

        if self.n >= self.m:
            result = linprog(-f,
                             A_ub=A[:self.n,      :], b_ub=b[:self.n],
                             A_eq=A[self.n:self.mpn, :], b_eq=b[self.n:self.mpn],
                             bounds=bounds, method='highs')
        else:
            result = linprog(-f,
                             A_ub=A[self.n:self.mpn, :], b_ub=b[self.n:self.mpn],
                             A_eq=A[:self.n,      :], b_eq=b[:self.n],
                             bounds=bounds, method='highs')

        if not result.success:
            print("WARNING: linprog failed:", result.message)
            return

        self.x = np.reshape(result.x, [self.n, self.m]).T  # (m, n)

    # ── Check win condition ───────────────────────────────────────────────────
    def check_win(self):
        self.barrier_region()
        self.val_mat()
        self.linporgram()

        [row, columns] = np.where(self.x == 1)

        for i in range(len(row)):
            self.evaders[row[i]].pursuer = columns[i]

        for j in range(len(columns)):
            self.pursuers[columns[j]].evader = row[j]

        check     = self.a * self.x
        check_min = min(np.reshape(check, (len(check) * len(check[0]), 1)))

        self.win = 1 if check_min[0] < 0 else 0

        mask = (self.alpha > 1) * self.x
        if mask.any():
            self.check_cond = 1
        else:
            self.check_cond = 0
            self.plot_contin()

    def get_pos(self, robot, index):
        pur_pos, ev_pos = initialise_game.get_positions()
        self.pursuers[self.assigned].updateRposition(pur_pos[self.assigned])
        self.evaders[index].updateRposition(ev_pos)
        print(self.pursuers[self.assigned])
        print(pur_pos)

    # ── Simulation loop ───────────────────────────────────────────────────────
    def plot_contin(self):
        done       = False
        t          = 0
        time_chunk = 1000
        pursuer_traj = np.zeros((self.n, time_chunk, 2))
        evader_traj  = np.zeros((self.m, time_chunk, 2))

        while not done:
            pursuer_traj[:, t, :] = np.array([p.position.T for p in self.pursuers])
            evader_traj[:, t, :]  = np.array([e.position.T for e in self.evaders])

            plt.clf()

            for j in range(self.n):
                plt.plot(pursuer_traj[j, :t+1, 0], pursuer_traj[j, :t+1, 1],
                         'r', label="Pursuer" if j == 0 else "")
                plt.scatter(self.pursuers[j].position[0], self.pursuers[j].position[1],
                            color='r', marker='o', s=100)

            for i in range(self.m):
                plt.plot(evader_traj[i, :t+1, 0], evader_traj[i, :t+1, 1],
                         'b', label="Evader" if i == 0 else "")
                plt.scatter(self.evaders[i].position[0], self.evaders[i].position[1],
                            color='b', marker='x', s=100)

            plt.scatter(0, 0, color='g', s=100, label="Target")
            plt.xlabel("X-axis")
            plt.ylabel("Y-axis")
            plt.title("Live Pursuer-Evader Trajectory")
            plt.legend()
            plt.grid(True)
            plt.pause(0.001)

            E_statuses = []
            for i, e in enumerate(self.evaders):
                if e.status == 0:
                    E_statuses.append(f"{i+1}: Not captured")
                elif e.status == 1:
                    E_statuses.append(f"{i+1}: Captured")
                elif e.status == 2:
                    E_statuses.append(f"{i+1}: Target Breached")

            print("\n\n--- Updating Status ---")
            print(f"Step {t}:\n{E_statuses}")

            if all(e.status == 1 for e in self.evaders):
                print("All evaders captured. Terminating simulation.")
                break

            done = self.step()
            t += 1

            if t >= pursuer_traj.shape[1]:
                pursuer_traj = np.concatenate(
                    (pursuer_traj, np.zeros((self.n, time_chunk, 2))), axis=1)
                evader_traj = np.concatenate(
                    (evader_traj, np.zeros((self.m, time_chunk, 2))), axis=1)

        plt.show()

    # ── Status updates ────────────────────────────────────────────────────────
    def updateStatus(self):
        for i, ev in enumerate(self.evaders):
            j = ev.pursuer
            if j is not None and isinstance(j, (int, np.integer)):
                pu       = self.pursuers[j]
                distance  = np.linalg.norm(pu.position - ev.position)
                distance1 = np.linalg.norm(ev.position - self.target)

                if distance < self.tolerance:
                    ev.status = 1
                    pu.status = 1
                elif distance1 < self.tolerance:
                    ev.status = 2
                    pu.status = 1

    def updateRstatus(self):
        for i, ev in enumerate(self.evaders):
            j = ev.pursuer
            if j is not None and isinstance(j, (int, np.integer)):
                pu       = self.pursuers[j]
                distance  = np.linalg.norm(pu.rposition - ev.rposition)
                distance1 = np.linalg.norm(ev.rposition - self.target)

                if distance < self.rtolerance:
                    ev.status = 5
                    pu.status = 5
                elif distance1 < self.tolerance:
                    ev.status = 4
                    pu.status = 5

    # ── Step ──────────────────────────────────────────────────────────────────
    def step(self):
        self.updateStatus()
        print("Step: Updating positions")

        if all(e.status == 1 for e in self.evaders):
            print("All evaders captured. Stopping simulation.")
            return True

        if any(e.status == 2 for e in self.evaders):
            print("Evader has breached the target point.")
            return True

        for i, ev in enumerate(self.evaders):
            if ev.status == 0:
                j = np.where(self.x[i, :] == 1)[0]
                if j.size > 0:
                    eva_retVel = ev.return_velocity(
                        self.pursuers[j[0]], self.B[i, j[0]], self.tolerance)
                    ev.updatePos(ev.position + self.timestep * eva_retVel)

        for j, pu in enumerate(self.pursuers):
            if pu.status == 0:
                i = np.where(self.x[:, j] == 1)[0]
                if i.size > 0:
                    self.assigned = i[0]
                    pur_retVel = pu.return_velocity(
                        self.evaders[i[0]], self.B[i[0], j], self.tolerance)
                    pu.updatePos(pu.position + self.timestep * pur_retVel)

        return False

    def r_step(self):
        self.updateRstatus()
        print("Step: Updating positions")

        if all(e.rstatus == 5 for e in self.evaders):
            print("All evaders captured. Stopping all robots")
            return True

        if any(e.rstatus == 4 for e in self.evaders):
            print("Evader has breached the target point. Stopping all robots")
            return True

        for i, ev in enumerate(self.evaders):
            if ev.status == 3:
                j = np.where(self.x[i, :] == 1)[0]
                if j.size > 0:
                    eva_retVel = ev.return_rvelocity(
                        self.pursuers[self.assigned], self.B[i, self.assigned], self.tolerance)
                    self.get_pos()
                    wheele = gogoal.OmniRobot(ev.rposition).move_to_target(eva_retVel)
                    print("Evader wheel velocity:", wheele)
                    send_vel("evader", wheele)

        for j, pu in enumerate(self.pursuers):
            if pu.status == 3:
                i = np.where(self.x[:, j] == 1)[0]
                if i.size > 0:
                    self.assigned = i[0]
                    self.get_pos()
                    pur_retVel = pu.return_rvelocity(
                        self.evaders[i[0]], self.B[i[0], j], self.tolerance)
                    wheelp = gogoal.OmniRobot(pu.rposition).move_to_target(pur_retVel)
                    print("Pursuer wheel velocity:", wheelp)
                    send_vel("pursuer" + str(j), wheelp)
            elif pu.status == 5:
                break