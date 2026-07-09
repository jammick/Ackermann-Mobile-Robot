$ErrorActionPreference = "Stop"
Import-Module Posh-SSH -ErrorAction Stop

$cred = New-Object System.Management.Automation.PSCredential(
    'sunrise',
    (ConvertTo-SecureString 'sunrise' -AsPlainText -Force)
)

# === 1. Copy SSH public key to robot (for scp) ===
Write-Host "=== Copying SSH key ==="
$s = New-SSHSession -ComputerName '192.168.3.183' -Port 22 -Credential $cred -AcceptKey -Force
$pubkey = Get-Content "$env:USERPROFILE\.ssh\id_rsa.pub" -Raw
$pubkey = $pubkey.Trim()
$cmd = "mkdir -p ~/.ssh && echo '$pubkey' >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
$result = Invoke-SSHCommand -SSHSession $s -Command $cmd
Write-Host $result.Output
if ($result.ExitStatus -ne 0) { Write-Host "Key copy warning: $($result.Error)" }
Remove-SSHSession -SSHSession $s

# === 2. Create remote directories ===
Write-Host "=== Creating directories ==="
$s = New-SSHSession -ComputerName '192.168.3.183' -Port 22 -Credential $cred -AcceptKey -Force
$result = Invoke-SSHCommand -SSHSession $s -Command 'mkdir -p /home/sunrise/ros2_ws/src/r3plus_manager/r3plus_manager'
Write-Host $result.Output
Remove-SSHSession -SSHSession $s

# === 3. Upload files via SFTP ===
Write-Host "=== Uploading files ==="
$sftp = New-SFTPSession -ComputerName '192.168.3.183' -Port 22 -Credential $cred -AcceptKey -Force

# Use Set-SFTPContent for text file upload
$localContent = Get-Content 'D:\文件\r3plus_manager\r3plus_manager\r3plus_manager_node.py' -Raw
Set-SFTPContent -SFTPSession $sftp -Value $localContent -RemotePath '/home/sunrise/ros2_ws/src/r3plus_manager/r3plus_manager/r3plus_manager_node.py'
Write-Host "Uploaded: r3plus_manager_node.py"

$localDeploy = Get-Content 'D:\文件\deploy_r3plus.sh' -Raw
Set-SFTPContent -SFTPSession $sftp -Value $localDeploy -RemotePath '/home/sunrise/deploy_r3plus.sh'
Write-Host "Uploaded: deploy_r3plus.sh"

Remove-SFTPSession -SFTPSession $sftp

# === 4. Build on robot ===
Write-Host "=== Building packages ==="
$s = New-SSHSession -ComputerName '192.168.3.183' -Port 22 -Credential $cred -AcceptKey -Force
$result = Invoke-SSHCommand -SSHSession $s -Command 'source /opt/ros/humble/setup.bash && cd /home/sunrise/ros2_ws && source install/setup.bash 2>/dev/null; colcon build --packages-select r3plus_manager 2>&1'
Write-Host $result.Output
Remove-SSHSession -SSHSession $s

Write-Host "=== DONE ==="
