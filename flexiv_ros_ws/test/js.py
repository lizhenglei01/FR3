# 从文件中提取的值
current_values = [0.79827, -0.1731, 0.05214]

# 上面的值
previous_values = [0.819242, -0.38242, 0.0611684]

# 计算差值
differences = [round(current - previous, 4) for current, previous in zip(current_values, previous_values)]
print(differences)



# 上面三个数
prev_values = [0.728883, -0.394602, -0.154658]

# 下面三个数
current_values = [0.75096, -0.31046, 0.04448]

# 计算差值
result = [current - prev for current, prev in zip(current_values, prev_values)]
print(result)