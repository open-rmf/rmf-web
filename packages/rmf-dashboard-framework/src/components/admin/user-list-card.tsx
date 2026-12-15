import {
  AccountCircle as AccountIcon,
  AddCircle as AddIcon,
  Delete as DeleteIcon,
  Search as SearchIcon,
} from '@mui/icons-material';
import {
  Button,
  Card,
  CardHeader,
  CardProps,
  IconButton,
  InputAdornment,
  styled,
  Table,
  TableBody,
  TableCell,
  TableContainer,
  TableHead,
  TablePagination,
  TableRow,
  TextField,
  Typography,
} from '@mui/material';
import React from 'react';
import { useNavigate } from 'react-router';

import { useAppController, useAsync } from '../../hooks';
import { ConfirmationDialog } from '../confirmation-dialog';
import { Loading } from '../loading';
import { CreateUserDialog, CreateUserDialogProps } from './create-user-dialog';

const ItemsPerPage = 20;

const prefix = 'user-list-card';
const classes = {
  controlsButton: `${prefix}-controls-button`,
  tableRow: `${prefix}-table-row`,
};
const StyledCard = styled((props: CardProps) => <Card {...props} />)(({ theme }) => ({
  [`& .${classes.controlsButton}`]: {
    float: 'right',
  },
  [`& .${classes.tableRow}`]: {
    cursor: 'pointer',
    '&:hover': {
      backgroundColor: theme.palette.action.hover,
    },
  },
}));

export interface UserListCardProps extends Pick<CreateUserDialogProps, 'createUser'> {
  searchUsers?: (search: string, limit: number, offset: number) => Promise<string[]> | string[];
  deleteUser?: (user: string) => Promise<void> | void;
}

export function UserListCard({
  searchUsers,
  deleteUser,
  createUser,
}: UserListCardProps): JSX.Element {
  const safeAsync = useAsync();
  const navigate = useNavigate();
  const [users, setUsers] = React.useState<string[]>([]);
  const [selectedUser, setSelectedUser] = React.useState<string | null>(null);
  const [search, setSearch] = React.useState('');
  const [searching, setSearching] = React.useState(false);
  const [searchInput, setSearchInput] = React.useState('');
  const searchTimer = React.useRef<number | undefined>(undefined);
  const [page, setPage] = React.useState(0);
  const [hasMore, setHasMore] = React.useState(false);
  const [openDeleteDialog, setOpenDeleteDialog] = React.useState(false);
  const [deleting, setDeleting] = React.useState(false);
  const [openCreateDialog, setOpenCreateDialog] = React.useState(false);
  const { showAlert } = useAppController();
  const [refreshCount, setRefreshCount] = React.useState(0);

  const refresh = React.useCallback(() => {
    setRefreshCount((c) => c + 1);
  }, []);

  React.useEffect(() => {
    return () => {
      clearTimeout(searchTimer.current);
    };
  }, []);

  React.useEffect(() => {
    if (!searchUsers) return;
    let ignore = false;

    (async () => {
      setSearching(true);
      try {
        const results = await safeAsync(searchUsers(search, ItemsPerPage + 1, ItemsPerPage * page));
        if (!ignore) {
          setHasMore(results.length > ItemsPerPage);
          setUsers(results.slice(0, ItemsPerPage));
        }
      } catch (e) {
        if (!ignore) {
          showAlert('error', `Failed to get users: ${(e as Error).message}`);
        }
      } finally {
        if (!ignore) {
          setSearching(false);
        }
      }
    })();

    return () => {
      ignore = true;
    };
  }, [page, search, searchUsers, showAlert, safeAsync, refreshCount]);

  return (
    <StyledCard variant="outlined">
      <CardHeader
        title="Users"
        titleTypographyProps={{ variant: 'h5' }}
        avatar={<AccountIcon fontSize="large" />}
        action={
          <>
            <TextField
              variant="outlined"
              id="search-users"
              label="Search Users"
              InputProps={{
                startAdornment: (
                  <InputAdornment position="start">
                    <SearchIcon />
                  </InputAdornment>
                ),
              }}
              value={searchInput}
              onChange={(ev) => {
                const newInput = ev.target.value;
                setSearchInput(newInput);
                clearTimeout(searchTimer.current);
                searchTimer.current = window.setTimeout(() => setSearch(newInput), 300);
              }}
            />
            <IconButton onClick={() => setOpenCreateDialog(true)} aria-label="create user">
              <AddIcon fontSize="large" />
            </IconButton>
          </>
        }
      />
      <TableContainer id="admin-user-table">
        <Loading loading={searching}>
          <Table size="small">
            <TableHead>
              <TableRow>
                <TableCell>Username</TableCell>
                <TableCell />
              </TableRow>
            </TableHead>
            <TableBody>
              {users.map((u) => (
                <TableRow key={u} className={classes.tableRow} onClick={() => navigate(`${u}`)}>
                  <TableCell>{u}</TableCell>
                  <TableCell>
                    <Button
                      variant="contained"
                      color="secondary"
                      startIcon={<DeleteIcon />}
                      className={classes.controlsButton}
                      onClick={(ev: React.MouseEvent) => {
                        ev.stopPropagation();
                        setSelectedUser(u);
                        setOpenDeleteDialog(true);
                      }}
                    >
                      Delete
                    </Button>
                  </TableCell>
                </TableRow>
              ))}
            </TableBody>
          </Table>
          {users.length === 0 && searching && <div style={{ height: 100 }} />}
        </Loading>
        <TablePagination
          count={hasMore ? -1 : page * ItemsPerPage + users.length}
          page={page}
          rowsPerPage={ItemsPerPage}
          rowsPerPageOptions={[ItemsPerPage]}
          onPageChange={(_: unknown, newPage: number) => setPage(newPage)}
        />
      </TableContainer>
      {openDeleteDialog && (
        <ConfirmationDialog
          open={openDeleteDialog}
          title="Confirm Delete"
          submitting={deleting}
          onClose={() => setOpenDeleteDialog(false)}
          onSubmit={async () => {
            setDeleting(true);
            try {
              selectedUser && deleteUser && (await safeAsync(deleteUser(selectedUser)));
              setDeleting(false);
              setOpenDeleteDialog(false);
              refresh();
            } catch (e) {
              setDeleting(false);
              showAlert('error', `Failed to delete user: ${(e as Error).message}`);
            }
          }}
        >
          <Typography>{`Are you sure you want to delete "${selectedUser}"?`}</Typography>
        </ConfirmationDialog>
      )}
      {openCreateDialog && (
        <CreateUserDialog
          open={openCreateDialog}
          setOpen={setOpenCreateDialog}
          createUser={
            createUser &&
            (async (user) => {
              await createUser(user);
              refresh();
            })
          }
        />
      )}
    </StyledCard>
  );
}
