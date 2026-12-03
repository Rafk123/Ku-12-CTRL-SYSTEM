import timeit
import numpy as np

# Создаем массив из 1 миллиона случайных чисел от -1 до 1
x = np.random.uniform(-1, 1, 1_000_000)

print("arctan:", timeit.timeit(lambda: np.arctan(x), number=100))
print("arcsin:", timeit.timeit(lambda: np.arcsin(x), number=100))
print("arccos:", timeit.timeit(lambda: np.arccos(x), number=100))
