from acados_template import AcadosModel, AcadosOcpSolver, AcadosOcp
import numpy as np


def print_solver_stats(solver,exit_status):
    """Print the most important statistics from the ACADOS solver."""
    runtime_ms = solver.get_stats("time_tot")
    nlp_iter = solver.get_stats("nlp_iter")
    sqp_iter = solver.get_stats("sqp_iter")
    qp_iter = solver.get_stats("qp_iter")
    primal_res = solver.get_residuals() if hasattr(solver, 'get_residuals') else None

    print("--- Solver Statistics ---")

    if exit_status == 0:
        print("Optimal solution found!")
    else:
        print("Solver did not converge or encountered an issue.")

    print(f"Runtime: {runtime_ms:.3f} seconds")

    #print(f"NLP iterations: {nlp_iter}")
    
    #print(f"SQP iterations: {sqp_iter}")
    
    #print(f"QP iterations: {qp_iter}")
    
    #print(f"Primal residuals: {primal_res}")
    
    print("-------------------------")